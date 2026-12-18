#include "PID.h"
#include <Arduino.h>
#include <esc_range.h>
#include <math.h>

/*
        Frente
     <-         ->
     M1    X    M2
       \   |   /
        \  |  /
    <------Z------> Y
        /  |  \
       /   |   \
     M3         M4
     ->         <-
M1 e M4 no sentido horário, M2 e M3 no sentido anti-horário
*/

// Construtor padrão. Os valores reais são definidos depois por Config() e Reset().
PID::PID()
{}

// Recebe as leituras atuais dos quatro eixos (X, Y, Z e Heading/guinada).
void PID::Input(double Xi, double Yi, double Zi, double Hi)
{
    Xinput = Xi;
    Yinput = Yi;
    Zinput = Zi;
    Hinput = Hi;
}

// Zera os estados internos de todos os eixos (integral, entrada anterior e saídas)
// e marca o instante atual como referência de tempo para o próximo cálculo.
void PID::Reset()
{
    XState = AxisState{};
    YState = AxisState{};
    ZState = AxisState{};
    HState = AxisState{};
    Xoutput = Youtput = Zoutput = Houtput = 0.0;
    lastRunMs = millis();
}

// Define os setpoints (valores desejados) de cada eixo.
void PID::Setpoint(double Xs, double Ys, double Zs, double Hs)
{
    Xsetpoint = Xs;
    Ysetpoint = Ys;
    Zsetpoint = Zs;
    Hsetpoint = Hs;
}

// Define os ganhos Kp (proporcional), Kd (derivativo) e Ki (integral) de cada eixo.
// Ao final, chama Reset() para começar do zero com os novos ganhos.
void PID::Config(double Xp, double Xd, double Xki,
                 double Yp, double Yd, double Yki,
                 double Zp, double Zd, double Zki,
                 double Hp, double Hd, double Hki)
{
    XKp = Xp;  XKd = Xd;  XKi = Xki;
    YKp = Yp;  YKd = Yd;  YKi = Yki;
    ZKp = Zp;  ZKd = Zd;  ZKi = Zki;
    HKp = Hp;  HKd = Hd;  HKi = Hki;
    Reset();
}

// Define a potência base dos motores (throttle), à qual as correções são somadas.
void PID::SetBaseThrottle(double Throttle) { BaseThrottle = Throttle; }

// Define o período mínimo, em milissegundos, entre cada execução do PID.
void PID::SetPeriod(unsigned long Period)
{
    PIDPeriod = Period;
}

/* Calcula a correção PID de um único eixo.
- active: se falso, o eixo fica desligado (saída 0 e integral zerada).
- input / setpoint: valor medido e valor desejado.
- kp, ki, kd: ganhos proporcional, integral e derivativo.
- outputMin / outputMax: limites da saída (saturação).
- dt: intervalo de tempo desde a última execução, em segundos.
- state: estado persistente do eixo (integral e entrada anterior).
retorna a correção já limitada entre outputMin e outputMax.
*/
double PID::updateAxis(bool active, double input, double setpoint,
                       double kp, double ki, double kd,
                       double outputMin, double outputMax,
                       double dt, AxisState &state)
{
    // Eixo desligado ou valores inválidos (NaN/infinito): zera a integral e não corrige
    if (!active || !isfinite(input) || !isfinite(setpoint))
    {
        state.integral = 0.0;
        state.previousInput = input;
        state.initialized = isfinite(input);
        return 0.0;
    }

    // Erro = desejado - medido
    const double error = setpoint - input;

    // Termo derivativo: usa a variação da entrada (não do erro) para evitar
    // "chutes" quando o setpoint muda. O sinal é invertido por causa disso.
    const double derivative = state.initialized && dt > 0.0
        ? -(input - state.previousInput) / dt
        : 0.0;

    // Primeira execução do eixo: inicializa a integral em zero
    if (!state.initialized)
    {
        state.integral = 0.0;
        state.initialized = true;
    }

    // Anti-windup: a integral é limitada para que ki * integral não ultrapasse
    // os limites de saída.
    const double candidateIntegral = state.integral + error * dt;
    const double integralLimit = ki != 0.0
        ? fmax(fabs(outputMin), fabs(outputMax)) / fabs(ki)
        : 0.0;
    const double boundedIntegral = ki != 0.0
        ? constrain(candidateIntegral, -integralLimit, integralLimit)
        : 0.0;

    // Saída crua do PID com a integral candidata
    double raw = kp * error + ki * boundedIntegral + kd * derivative;

    // Se a saída já está saturada e o erro empurra ainda mais para o limite,
    // não atualiza a integral (evita acúmulo que só piora a saturação).
    const bool saturationWorsenedByIntegral =
        (raw > outputMax && error > 0.0) ||
        (raw < outputMin && error < 0.0);
    if (!saturationWorsenedByIntegral)
        state.integral = boundedIntegral;
    else
        raw = kp * error + ki * state.integral + kd * derivative;

    // Guarda a entrada atual para o cálculo derivativo da próxima vez
    state.previousInput = input;

    // Limita a saída final aos valores permitidos
    return constrain(raw, outputMin, outputMax);
}

// Executa o controle PID dos quatro eixos. Só calcula quando já passou
// PIDPeriod milissegundos desde a última execução; caso contrário, mantém
// a saída em zero para os eixos que não estão ativos.
void PID::RunPID(bool X, bool Y, bool Z, bool H)
{
    const unsigned long now = millis();
    const unsigned long elapsedMs = now - lastRunMs;

    // Ainda não é hora de rodar: zera apenas os eixos desativados
    if (elapsedMs < PIDPeriod)
    {
        if (!X) Xoutput = 0.0;
        if (!Y) Youtput = 0.0;
        if (!Z) Zoutput = 0.0;
        if (!H) Houtput = 0.0;
        return;
    }

    lastRunMs = now;
    // Converte o tempo decorrido para segundos, limitado entre 1 ms e 250 ms
    // para evitar cálculos instáveis em caso de atrasos grandes.
    const double dt = constrain(elapsedMs * 0.001, 0.001, 0.25);

    // Calcula a correção de cada eixo.
    // X e Y: limites de ±150. Z: ±100. Heading (H): ±15.
    Xoutput = updateAxis(X, Xinput, Xsetpoint, XKp, XKi, XKd,
                         -150.0, 150.0, dt, XState);
    Youtput = updateAxis(Y, Yinput, Ysetpoint, YKp, YKi, YKd,
                         -150.0, 150.0, dt, YState);
    Zoutput = updateAxis(Z, Zinput, Zsetpoint, ZKp, ZKi, ZKd,
                         -100.0, 100.0, dt, ZState);
    Houtput = updateAxis(H, Hinput, Hsetpoint, HKp, HKi, HKd,
                         -15.0, 15.0, dt, HState);
}

// Devolve as correções atuais dos quatro eixos (sem recalcular).
void PID::GetCorrections(double &x, double &y, double &z, double &h) const
{
    x = Xoutput;
    y = Youtput;
    z = Zoutput;
    h = Houtput;
}

// Calcula a potência do motor M1 (frente-esquerda, sentido horário):
// throttle base + correções de X, Y, Z e H, limitada aos valores mínimo e máximo do ESC.
double PID::GetM1()
{
    M1 = BaseThrottle + Xoutput - Youtput + Zoutput + Houtput;
    if (M1 < ESC_MIN_FLIGHT_US) M1 = ESC_MIN_FLIGHT_US;
    if (M1 > ESC_MAX_US) M1 = ESC_MAX_US;
    return M1;
}

// Calcula a potência do motor M2 (frente-direita, sentido anti-horário).
// Os limites mínimos aqui usam uma constante específica do M2.
double PID::GetM2()
{
    M2 = BaseThrottle - Xoutput - Youtput - Zoutput + Houtput;
    if (M2 < ESC_MIN_FLIGHT_M2_US) M2 = ESC_MIN_FLIGHT_M2_US;
    if (M2 > ESC_MAX_US) M2 = ESC_MAX_US;
    return M2;
}

// Calcula a potência do motor M3 (traseiro-esquerdo, sentido anti-horário).
// Usa um mínimo específico definido em ESC_MIN_FLIGHT_M3_US.
double PID::GetM3()
{
    M3 = BaseThrottle + Xoutput + Youtput - Zoutput + Houtput;
    if (M3 < ESC_MIN_FLIGHT_M3_US) M3 = ESC_MIN_FLIGHT_M3_US;
    if (M3 > ESC_MAX_US) M3 = ESC_MAX_US;
    return M3;
}

// Calcula a potência do motor M4 (traseiro-direito, sentido horário):
// throttle base + correções, limitada aos valores do ESC.
double PID::GetM4()
{
    M4 = BaseThrottle - Xoutput + Youtput + Zoutput + Houtput;
    if (M4 < ESC_MIN_FLIGHT_US) M4 = ESC_MIN_FLIGHT_US;
    if (M4 > ESC_MAX_US) M4 = ESC_MAX_US;
    return M4;
}