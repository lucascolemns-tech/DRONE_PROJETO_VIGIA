#include "auxiliar2ESP.h"
#include <math.h>

AUX_ESP_Drone::AUX_ESP_Drone()
    : bmp(0x77), kf(0.1f, 0.5f)
{}

void AUX_ESP_Drone::indicarEtapaSetup(uint8_t etapa)
{
    digitalWrite(LED_BUILTIN, (etapa % 2) ? LOW : HIGH); //função auxiliar para debug visual 
    #if defined(ESP32_DEBUG_SERIAL)
        Serial.printf("ESP32 setup stage=%d\n", etapa);
    #endif
}

//função auxiliar para calculo da altitude em relação ao ponto de início
float AUX_ESP_Drone::altitude_barometrica_relativa(float pressaoPa)
{
    if (!isfinite(pressaoPa) || pressaoPa <= 0.0f ||
        !isfinite(pressao_referencia_pa) || pressao_referencia_pa <= 0.0f)
        return NAN;
    return 44330.0f * (1.0f - powf(pressaoPa / pressao_referencia_pa, 0.1903f));
}

//funções auxiliares do módulo magnetômetro
bool AUX_ESP_Drone::mag_requisito_ok() const { return mag_pronto; }
bool AUX_ESP_Drone::mag_voo_ok() const { return mag_pronto && millis() - tempoMagValidoMs <= 250; }
bool AUX_ESP_Drone::mag_calibrando() const { return magnetometro.getCalibrando(); }
bool AUX_ESP_Drone::pode_ficar_pronto() const{ return esc_pronto && esc.prontoParaControle() && mpu_pronto && bmp_pronto && mag_requisito_ok(); }

void AUX_ESP_Drone::iniciar() //inicialização das comunicações e sensores
{
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, LOW);

    esc_pronto = esc.armarESC();
    indicarEtapaSetup(1);

    Wire.begin(21, 22);
    Wire.setClock(400000);
    indicarEtapaSetup(2);

    sensores_init();
    indicarEtapaSetup(3);
    pid_init();

    tempoAnteriorUs = micros();
    tempoRetryMs = millis();
    tempoUltimoTelemetryMs = millis();
    indicarEtapaSetup(4);
}

bool AUX_ESP_Drone::bmp_init()
{
    bmp.pressao = 0.0f;
    bmp.temperatura = 0.0f;
    if (!bmp.inicializar())
        return false;

    const unsigned long inicioMs = millis();
    while (millis() - inicioMs < 2000) //rodar o bmp por 2segundos e testar o retorno de valores válidso
    {
        bmp.lerBMP();
        if (isfinite(bmp.pressao) && bmp.pressao > 0.0f)
            return true;
        delay(20);
    }
    return false;
}

void AUX_ESP_Drone::sensores_init()
{
    //inicia os três módulos essenciais
    mpu_pronto = mpu.inicializar() && mpu.calibrarMPU();
    bmp_pronto = bmp_init();
    mag_pronto = magnetometro.mag_init();

    if (bmp_pronto)
    {
        pressao_referencia_pa = bmp.pressao;
        pressao_filtrada_pa = bmp.pressao;
        pressao_filtrada_pronta = true;
        kf.reset(0.0f, 0.0f); //reseta kalman na leitura inicial
    }

    #if defined(ESP32_DEBUG_SERIAL)
        Serial.printf("Sensors: MPU=%s BMP180=%s HMC5883L=%s ESC=%s\n",
                    mpu_pronto ? "OK" : "FALHA",
                    bmp_pronto ? "OK" : "FALHA",
                    mag_pronto ? "OK" : "FALHA",
                    esc_pronto ? "OK" : "FALHA");
    #endif

    estado = pode_ficar_pronto() ? PRONTO : DESLIGADO;
}

void AUX_ESP_Drone::pid_init()
{
    pid.Config(5.0, 0.8, 0.03,
               5.0, 0.8, 0.03,
               3.0, 0.5, 0.01,
               0.0, 0.0, 0.0);
    pid.SetPeriod(10);
    pid.SetBaseThrottle(ESC_MIN_FLIGHT_US);
    pid.Setpoint(0.0, 0.0, 0.0, 0.0);
    pid.Reset();
}

bool AUX_ESP_Drone::configurarPID(float kp, float ki, float kd, EixoPID eixo)
{
    if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd) ||
        kp < 0.0f || kp > 10.0f || ki < 0.0f || ki > 1.0f ||
        kd < 0.0f || kd > 2.0f || estado == VOANDO || throttle_ref > 0.02f)
        return false;

    switch (eixo)
    {
    case EIXO_X: kpX = kp; kiX = ki; kdX = kd; break;
    case EIXO_Y: kpY = kp; kiY = ki; kdY = kd; break;
    case EIXO_Z: kpZ = kp; kiZ = ki; kdZ = kd; break;
    case EIXO_ALT: kpAlt = kp; kiAlt = ki; kdAlt = kd; break;
    case EIXO_TODOS:
        kpX = kpY = kpZ = kp;
        kiX = kiY = kiZ = ki;
        kdX = kdY = kdZ = kd;
        break;
    default: return false;
    }

    pid.Config(kpX, kdX, kiX,
               kpY, kdY, kiY,
               kpZ, kdZ, kiZ,
               kpAlt, kdAlt, kiAlt);
    pid.Reset();
    return true;
}

bool AUX_ESP_Drone::configurarModoPID(bool calibracao, EixoPID eixo,
                                      bool altitudeAtiva)
{
    if (estado == VOANDO ||
        static_cast<uint8_t>(eixo) > static_cast<uint8_t>(EIXO_ALT))
        return false;

    modoCalibracaoPID = calibracao;
    eixoCalibracaoPID = eixo;
    altitudePIDAtiva = altitudeAtiva;
    pid.Reset();
    return true;
}

void AUX_ESP_Drone::configurarReferenciaGrafico(bool ativa, EixoPID eixo,
                                                float valor)
{
    if (!ativa)
    {
        referenciaGraficoAtiva = false;
        return;
    }

    const float limite = eixo == EIXO_ALT ? 10.0f : 45.0f;
    if (static_cast<uint8_t>(eixo) > static_cast<uint8_t>(EIXO_ALT) ||
        !isfinite(valor) || fabsf(valor) > limite)
    {
        referenciaGraficoAtiva = false;
        return;
    }

    referenciaGraficoAtiva = true;
    eixoReferenciaGrafico = eixo;
    valorReferenciaGrafico = valor;
}

void AUX_ESP_Drone::receberComando(float roll, float pitch, float yaw, float throttle,
                                   bool comandoDisponivel, bool calibrarMag)
{
    const bool pedidoCalibracao = calibrarMag;
    if (pedidoCalibracao && !calibracao_mag_anterior)
    {
        // Calibration is accepted whenever flight is disarmed. Requiring a
        // near-zero throttle setpoint was incorrect for this controller: stick
        // center maps to 0.5, even though all ESCs are held at 1000 us in PRONTO.
        if (estado != VOANDO)
        {
            if (!magnetometro.iniciarCalibracao())
                magnetometro.rejeitarCalibracao();
        }
        else
            magnetometro.rejeitarCalibracao();
    } //checa se ocorre um erro durante a calibração que a rejeita imediatamente 
    calibracao_mag_anterior = pedidoCalibracao; //não precisa mais ser calibrado
    
    if (!comandoDisponivel || !isfinite(roll) || !isfinite(pitch) || !isfinite(yaw) ||
        !isfinite(throttle) || fabsf(roll) > 45.0f || fabsf(pitch) > 45.0f ||
        fabsf(yaw) > 180.0f || throttle < 0.0f || throttle > 1.0f) //checa se os valores recebidos são válidos
    {
        comando_valido = false;
        roll_ref = 0.0f;
        pitch_ref = 0.0f;
        yaw_ref = 0.0f;
        throttle_ref = 0.0f;
        temporizando_neutro = false;
        neutro_armar_confirmado = false;
        if (estado == VOANDO)
        {
            // An unavailable or invalid command is an immediate disarm. The
            // Wi-Fi layer keeps a valid setpoint available while its session
            // is connected, so this path means explicit stop or link loss.
            estado = pode_ficar_pronto() ? PRONTO : DESLIGADO;
            throttle_atual_us = ESC_MIN_US;
            for (int &saida : motoresSaidaUs)
                saida = ESC_MIN_US;
            esc.parar();
            pid.Reset();
        }
        return;
    }

    //operação padrão
    roll_ref = roll;
    pitch_ref = pitch;
    yaw_ref = yaw;
    throttle_ref = throttle;
    tempoComandoMs = millis();
    comando_valido = true;

    const bool controlesNeutros = fabsf(roll_ref) <= 2.0f &&
                                  fabsf(pitch_ref) <= 2.0f &&
                                  fabsf(yaw_ref) <= 2.0f;
    if (estado == PRONTO && !mag_calibrando() &&
        throttle_ref <= THROTTLE_NEUTRAL_MAX && controlesNeutros)
    {
        if (!temporizando_neutro)
        {
            tempoNeutroMs = millis();
            temporizando_neutro = true;
        }
        if (millis() - tempoNeutroMs >= 500)
            neutro_armar_confirmado = true;
    }
    else if (estado == PRONTO && !mag_calibrando() && controlesNeutros &&
             throttle_ref > THROTTLE_NEUTRAL_MAX &&
             throttle_ref < THROTTLE_MIN_ARM)
    {
        // Require a 500 ms neutral confirmation, then a deliberate throttle
        // raise. Small throttle noise is not allowed to arm the ESCs.
        temporizando_neutro = false;
    }
    else if (estado == PRONTO && !mag_calibrando() && controlesNeutros &&
             throttle_ref >= THROTTLE_MIN_ARM)
    {
        temporizando_neutro = false;
        if (neutro_armar_confirmado && pode_ficar_pronto() && mag_amostra_valida)
        {
            estado = VOANDO;
            throttle_atual_us = ESC_MIN_FLIGHT_US;
            tempoPIDMs = millis() - 10;
            pressao_referencia_pa = pressao_filtrada_pronta ? pressao_filtrada_pa : bmp.pressao;
            kf.reset(0.0f, 0.0f);
            yaw_alvo = mpu.angulo_z;
            neutro_armar_confirmado = false;
        }
        else
            neutro_armar_confirmado = false;
    }
    else if (estado == PRONTO)
    {
        temporizando_neutro = false;
        neutro_armar_confirmado = false;
    }
}

void AUX_ESP_Drone::sensores_ler()
{
    const unsigned long agoraMs = millis();
    bool magAmostraNova = false;

    const unsigned long agoraUs = micros();
    if (agoraUs - tempoMagUs >= 20000)
    {
        tempoMagUs = agoraUs;
        mag_amostra_valida = magnetometro.mag_ler();
        magAmostraNova = mag_amostra_valida;
        if (mag_amostra_valida)
        {
            falhasMag = 0;
            tempoMagValidoMs = millis();
        }
        else if (falhasMag < UINT8_MAX)
        {
            ++falhasMag;
            if (falhasMag >= 5 && millis() - tempoMagValidoMs > 250)
                mag_pronto = false;
        }
    }

    if (mpu_pronto)
    {
        if (mpu.lerMPU())
        {
            tempoMpuValidoMs = millis();
            mpu.MPUcalculos(magnetometro.getX(), magnetometro.getY(), magnetometro.getZ(),
                            USAR_MAG && magAmostraNova && magnetometro.getCalibrado());
        }
        else if (millis() - tempoMpuValidoMs > 50)
            mpu_pronto = false;
    }

    if (bmp_pronto && agoraMs - tempoBMPMs >= 10)
    {
        tempoBMPMs = agoraMs;
        if (!bmp.lerBMP() && bmp.idadeAmostraMs() > 250)
            bmp_pronto = false;
    }
}

void AUX_ESP_Drone::kalman_atualizar(float dt)
{
    if (estado != VOANDO)
    {
        kf.setAlt(0.0f);
        kf.setVel(0.0f);
    }

    if (!mpu_pronto || !bmp_pronto || !isfinite(bmp.pressao) || bmp.pressao <= 0.0f)
        return;

    kf.CHUTE(mpu.filtro_z, dt);

    static unsigned long tempoBaroAnteriorMs = 0;
    const unsigned long tempoAmostraMs = bmp.tempoAmostraMs();
    if (tempoAmostraMs != 0 && tempoAmostraMs != tempoBaroAnteriorMs)
    {
        if (!pressao_filtrada_pronta)
        {
            pressao_filtrada_pa = bmp.pressao;
            pressao_referencia_pa = bmp.pressao;
            pressao_filtrada_pronta = true;
        }
        else
            pressao_filtrada_pa += FILTRO_PRESSAO_ALPHA * (bmp.pressao - pressao_filtrada_pa);

        if (estado != VOANDO)
        {
            if (!isfinite(pressao_referencia_pa) || pressao_referencia_pa <= 0.0f)
                pressao_referencia_pa = pressao_filtrada_pa;
            else
                pressao_referencia_pa += FILTRO_REFERENCIA_SOLO_ALPHA *
                                         (pressao_filtrada_pa - pressao_referencia_pa);
        }

        const float baroAlt = altitude_barometrica_relativa(pressao_filtrada_pa);
        if (isfinite(baroAlt))
            kf.atualizarKALMAN(baroAlt);
        tempoBaroAnteriorMs = tempoAmostraMs;
    }

    if (estado != VOANDO)
    {
        kf.setAlt(0.0f);
        kf.setVel(0.0f);
    }
}

void AUX_ESP_Drone::motores_escrever()
{
    const unsigned long agoraMs = millis();
    const unsigned long intervaloMs = agoraMs - tempoPIDMs;
    if (intervaloMs < 10)
        return;
    tempoPIDMs = agoraMs;

    float dt = intervaloMs * 0.001f;
    if (dt <= 0.0f || dt > 0.1f)
        dt = 0.01f;

    // Before arming, keep every ESC at the disarmed minimum pulse.
    if (estado == DESLIGADO || estado == PRONTO)
    {
        throttle_atual_us = ESC_MIN_US;
        pid.SetBaseThrottle(ESC_MIN_FLIGHT_US);
        if (mpu_pronto && isfinite(mpu.angulo_x) &&
            isfinite(mpu.angulo_y) && isfinite(mpu.angulo_z))
        {
            // Track the current attitude while disarmed. The PID output is
            // ignored, but its derivative state is ready before arming.
            yaw_alvo = mpu.angulo_z;
            pid.Setpoint(roll_ref, pitch_ref, yaw_alvo, 0.0);
            pid.Input(mpu.angulo_x, mpu.angulo_y, mpu.angulo_z, 0.0);
            const bool xAtivo = !modoCalibracaoPID || eixoCalibracaoPID == EIXO_X;
            const bool yAtivo = !modoCalibracaoPID || eixoCalibracaoPID == EIXO_Y;
            const bool zAtivo = !modoCalibracaoPID || eixoCalibracaoPID == EIXO_Z;
            const bool altitudeAtiva = modoCalibracaoPID
                ? eixoCalibracaoPID == EIXO_ALT : altitudePIDAtiva;
            pid.RunPID(xAtivo, yAtivo, zAtivo, altitudeAtiva);
        }
        else
            pid.RunPID(false, false, false, false);
        for (int &saida : motoresSaidaUs)
            saida = ESC_MIN_US;
        esc.ESCRodar(motoresSaidaUs[0], motoresSaidaUs[1],
                     motoresSaidaUs[2], motoresSaidaUs[3]);
        return;
    }

    const int minimoM1Us = ESC_MIN_FLIGHT_US;
    const int minimoM2Us = ESC_MIN_FLIGHT_M2_US;
    const int minimoM3Us = ESC_MIN_FLIGHT_M3_US;
    const int minimoM4Us = ESC_MIN_FLIGHT_US;
    // Preserve the armed idle pulse and ramp throttle upward from it. The
    // 1000 us disarmed pulse is never used as a flight throttle target.
    const float throttleAlvo = ESC_MIN_FLIGHT_US +
                               throttle_ref * (ESC_MAX_US - ESC_MIN_FLIGHT_US);
    const float deltaMax = TAXA_VARIACAO_THROTTLE_US_S * dt;
    const float erroThrottle = throttleAlvo - throttle_atual_us;
    if (fabsf(erroThrottle) <= deltaMax)
        throttle_atual_us = throttleAlvo;
    else
        throttle_atual_us += copysignf(deltaMax, erroThrottle);

    pid.SetBaseThrottle(throttle_atual_us);
    yaw_alvo += yaw_ref * dt;
    while (yaw_alvo > 180.0f) yaw_alvo -= 360.0f;
    while (yaw_alvo < -180.0f) yaw_alvo += 360.0f;

    float rollSetpoint = roll_ref;
    float pitchSetpoint = pitch_ref;
    float yawSetpoint = yaw_alvo;
    float altitudeSetpoint = 0.0f;
    if (referenciaGraficoAtiva)
    {
        switch (eixoReferenciaGrafico)
        {
        case EIXO_X: rollSetpoint = valorReferenciaGrafico; break;
        case EIXO_Y: pitchSetpoint = valorReferenciaGrafico; break;
        case EIXO_Z: yawSetpoint = valorReferenciaGrafico; break;
        case EIXO_ALT: altitudeSetpoint = valorReferenciaGrafico; break;
        default: break;
        }
    }

    const float erroYaw = yawSetpoint - mpu.angulo_z;
    if (erroYaw > 180.0f) yawSetpoint -= 360.0f;
    else if (erroYaw < -180.0f) yawSetpoint += 360.0f;

    pid.Setpoint(rollSetpoint, pitchSetpoint, yawSetpoint, altitudeSetpoint);
    pid.Input(mpu.angulo_x, mpu.angulo_y, mpu.angulo_z, kf.getAlt());
    const bool xAtivo = !modoCalibracaoPID || eixoCalibracaoPID == EIXO_X;
    const bool yAtivo = !modoCalibracaoPID || eixoCalibracaoPID == EIXO_Y;
    const bool zAtivo = !modoCalibracaoPID || eixoCalibracaoPID == EIXO_Z;
    const bool altitudeAtiva = modoCalibracaoPID
        ? eixoCalibracaoPID == EIXO_ALT : altitudePIDAtiva;
    pid.RunPID(xAtivo, yAtivo, zAtivo, altitudeAtiva);

    motoresSaidaUs[0] = constrain(static_cast<int>(pid.GetM1()), minimoM1Us, ESC_MAX_US);
    motoresSaidaUs[1] = constrain(static_cast<int>(pid.GetM2()), minimoM2Us, ESC_MAX_US);
    motoresSaidaUs[2] = constrain(static_cast<int>(pid.GetM3()), minimoM3Us, ESC_MAX_US);
    motoresSaidaUs[3] = constrain(static_cast<int>(pid.GetM4()), minimoM4Us, ESC_MAX_US);
    esc.ESCRodar(motoresSaidaUs[0], motoresSaidaUs[1], motoresSaidaUs[2],
                 motoresSaidaUs[3], minimoM1Us, minimoM2Us,
                 minimoM3Us, minimoM4Us);

#if defined(ESP32_DEBUG_SERIAL)
    static unsigned long ultimoDebugPIDMs = 0;
    if (agoraMs - ultimoDebugPIDMs >= 250)
    {
        ultimoDebugPIDMs = agoraMs;
        double x = 0.0, y = 0.0, z = 0.0, h = 0.0;
        pid.GetCorrections(x, y, z, h);
        Serial.printf("PID,ang=%.1f/%.1f/%.1f,sp=%.1f/%.1f/%.1f,corr=%.1f/%.1f/%.1f/%.1f,base=%.0f,mot=%d/%d/%d/%d\n",
                      mpu.angulo_x, mpu.angulo_y, mpu.angulo_z,
                      rollSetpoint, pitchSetpoint, yawSetpoint,
                      x, y, z, h, throttle_atual_us,
                      motoresSaidaUs[0], motoresSaidaUs[1],
                      motoresSaidaUs[2], motoresSaidaUs[3]);
    }
#endif
}

void AUX_ESP_Drone::tentar_reconectar()
{
    if (millis() - tempoRetryMs < 2000)
        return;
    tempoRetryMs = millis();

    if (!esc_pronto)
        esc_pronto = esc.armarESC();
    if (!mpu_pronto)
        mpu_pronto = mpu.inicializar() && mpu.calibrarMPU();
    if (!bmp_pronto)
        bmp_pronto = bmp_init();
    if (!mag_pronto)
        mag_pronto = magnetometro.mag_init();

    if (bmp_pronto && !pressao_filtrada_pronta && bmp.pressao > 0.0f)
    {
        pressao_referencia_pa = bmp.pressao;
        pressao_filtrada_pa = bmp.pressao;
        pressao_filtrada_pronta = true;
        kf.reset(0.0f, 0.0f);
    }
    if (estado == DESLIGADO && pode_ficar_pronto())
        estado = PRONTO;
}

void AUX_ESP_Drone::rodar()
{
    tentar_reconectar();
    sensores_ler();

    if (estado == PRONTO && !pode_ficar_pronto())
        estado = DESLIGADO;

    const unsigned long agoraUs = micros();
    float dt = (agoraUs - tempoAnteriorUs) * 0.000001f;
    tempoAnteriorUs = agoraUs;
    if (dt <= 0.0f || dt > 0.1f)
        dt = 0.01f;

    kalman_atualizar(dt);
    
    motores_escrever();

    digitalWrite(LED_BUILTIN, (millis() / 250) % 2);
}

bool AUX_ESP_Drone::telemetriaOk() const
{
    return pode_ficar_pronto() && mag_voo_ok() && mpu_pronto &&
           millis() - tempoMpuValidoMs <= 50 && bmp_pronto &&
           bmp.idadeAmostraMs() <= 250;
}

void AUX_ESP_Drone::obterTelemetria(float dados[12]) const
{
    dados[0] = isfinite(mpu.angulo_x) ? mpu.angulo_x : 0.0f;
    dados[1] = isfinite(mpu.angulo_y) ? mpu.angulo_y : 0.0f;
    dados[2] = isfinite(mpu.angulo_z) ? mpu.angulo_z : 0.0f;
    dados[3] = isfinite(kf.getAlt()) ? kf.getAlt() : 0.0f;
    dados[4] = isfinite(kf.getVel()) ? kf.getVel() : 0.0f;
    dados[5] = isfinite(bmp.temperatura) ? bmp.temperatura : 0.0f;
    dados[6] = static_cast<float>(motoresSaidaUs[0]);
    dados[7] = static_cast<float>(motoresSaidaUs[1]);
    dados[8] = static_cast<float>(motoresSaidaUs[2]);
    dados[9] = static_cast<float>(motoresSaidaUs[3]);
    dados[10] = static_cast<float>(magnetometro.getStatus());
    dados[11] = magnetometro.getProgresso();
}
