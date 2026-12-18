#include "auxiliar1ESP.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

AUX_ESP_WiFi::AUX_ESP_WiFi(AUX_ESP_Drone &droneControl)
    : drone(droneControl)
{}

void AUX_ESP_WiFi::iniciar()
{
    internet.internet_init();
}

bool AUX_ESP_WiFi::cliente_ok()
{
    return internet.internet_conectado();
}

bool AUX_ESP_WiFi::comando_ok()
{
    return comandoClienteValido && cliente_ok() &&
           millis() - tempoUltimoComandoMs <= TEMPO_MAX_COMANDO;
}

void AUX_ESP_WiFi::verificar_sessao()
{
    internet.internet_verificarCliente();

    const bool conectado = cliente_ok();
    const uint32_t sessao = internet.internet_sessao();
    if (sessao != ultimaSessaoCliente || conectado != clienteConectadoAnterior)
    {
        roll_ref = 0.0f;
        pitch_ref = 0.0f;
        yaw_ref = 0.0f;
        throttle_ref = 0.0f;
        comandoClienteValido = false;
        referenciaGraficoAtiva = false;
        calibracaoMagPendente = false;
        drone.receberComando(0.0f, 0.0f, 0.0f, 0.0f, false, false);
        ultimaSessaoCliente = sessao;
        clienteConectadoAnterior = conectado;
    }
}

bool AUX_ESP_WiFi::parseComando(const String &cmd)
{
    if (cmd.length() == 0 || cmd.length() >= 96)
        return false;

    char dados[96];
    cmd.toCharArray(dados, sizeof(dados));
    float valores[4];
    if (!parseCamposFloat(dados, valores, 4) ||
        fabsf(valores[0]) > 45.0f || fabsf(valores[1]) > 45.0f ||
        fabsf(valores[2]) > 180.0f || valores[3] < 0.0f || valores[3] > 1.0f)
        return false;

    roll_ref = valores[0];
    pitch_ref = valores[1];
    yaw_ref = valores[2];
    throttle_ref = valores[3];
    tempoUltimoComandoMs = millis();
    comandoClienteValido = true;
    return true;
}

bool AUX_ESP_WiFi::parseCamposFloat(char *cursor, float *valores, uint8_t quantidade) const
{
    for (uint8_t i = 0; i < quantidade; ++i)
    {
        char *fim = nullptr;
        valores[i] = strtof(cursor, &fim);
        if (fim == cursor || !isfinite(valores[i]))
            return false;

        if (i + 1 < quantidade)
        {
            if (*fim != ',')
                return false;
            cursor = fim + 1;
        }
        else if (*fim != '\0')
            return false;
    }
    return true;
}

bool AUX_ESP_WiFi::parseConfiguracaoPID(const String &cmd)
{
    if (cmd.length() <= 4 || cmd.length() >= 96)
        return false;

    char dados[96];
    cmd.toCharArray(dados, sizeof(dados));
    if (strncmp(dados, "PID,", 4) != 0)
        return false;

    char *argumentos = dados + 4;
    char *separador = strchr(argumentos, ',');
    AUX_ESP_Drone::EixoPID eixo = AUX_ESP_Drone::EIXO_TODOS;
    char *cursorValores = argumentos;
    if (separador != nullptr)
    {
        *separador = '\0';
        if (strcmp(argumentos, "X") == 0)
            eixo = AUX_ESP_Drone::EIXO_X;
        else if (strcmp(argumentos, "Y") == 0)
            eixo = AUX_ESP_Drone::EIXO_Y;
        else if (strcmp(argumentos, "Z") == 0)
            eixo = AUX_ESP_Drone::EIXO_Z;
        else if (strcmp(argumentos, "ALT") == 0)
            eixo = AUX_ESP_Drone::EIXO_ALT;
        else if (strcmp(argumentos, "ALL") != 0)
            eixo = AUX_ESP_Drone::EIXO_TODOS;
        if (eixo != AUX_ESP_Drone::EIXO_TODOS || strcmp(argumentos, "ALL") == 0)
            cursorValores = separador + 1;
        else
            *separador = ','; // Older clients send PID,kp,ki,kd without an axis name.
    }

    float valores[3];
    if (!parseCamposFloat(cursorValores, valores, 3) ||
        valores[0] < 0.0f || valores[0] > 10.0f ||
        valores[1] < 0.0f || valores[1] > 1.0f ||
        valores[2] < 0.0f || valores[2] > 2.0f)
        return false;

    kpPendente = valores[0];
    kiPendente = valores[1];
    kdPendente = valores[2];
    eixoPIDPendente = eixo;
    pidConfiguracaoPendente = true;
    return true;
}

bool AUX_ESP_WiFi::parseModoPID(const String &cmd)
{
    if (cmd.length() >= 48)
        return false;

    char dados[48];
    cmd.toCharArray(dados, sizeof(dados));
    char *contexto = nullptr;
    char *comando = strtok_r(dados, ",", &contexto);
    char *calibracao = strtok_r(nullptr, ",", &contexto);
    char *alvo = strtok_r(nullptr, ",", &contexto);
    char *altitude = strtok_r(nullptr, ",", &contexto);
    if (comando == nullptr || strcmp(comando, "MODE") != 0 ||
        calibracao == nullptr || alvo == nullptr || altitude == nullptr ||
        strtok_r(nullptr, ",", &contexto) != nullptr ||
        (strcmp(calibracao, "0") != 0 && strcmp(calibracao, "1") != 0) ||
        (strcmp(altitude, "0") != 0 && strcmp(altitude, "1") != 0))
        return false;

    AUX_ESP_Drone::EixoPID eixo;
    if (strcmp(alvo, "X") == 0)
        eixo = AUX_ESP_Drone::EIXO_X;
    else if (strcmp(alvo, "Y") == 0)
        eixo = AUX_ESP_Drone::EIXO_Y;
    else if (strcmp(alvo, "Z") == 0)
        eixo = AUX_ESP_Drone::EIXO_Z;
    else if (strcmp(alvo, "ALT") == 0)
        eixo = AUX_ESP_Drone::EIXO_ALT;
    else
        return false;

    return drone.configurarModoPID(strcmp(calibracao, "1") == 0, eixo,
                                   strcmp(altitude, "1") == 0);
}

bool AUX_ESP_WiFi::parseReferenciaGrafico(const String &cmd)
{
    if (cmd.length() <= 4 || cmd.length() >= 96)
        return false;

    char dados[96];
    cmd.toCharArray(dados, sizeof(dados));
    if (strncmp(dados, "REF,", 4) != 0)
        return false;

    char *argumentos = dados + 4;
    char *separadorAlvo = strchr(argumentos, ',');
    if (separadorAlvo == nullptr)
        return false;

    *separadorAlvo = '\0';
    AUX_ESP_Drone::EixoPID eixo = AUX_ESP_Drone::EIXO_X;
    char *modo = argumentos;
    if (strcmp(argumentos, "X") == 0)
    {
        eixo = AUX_ESP_Drone::EIXO_X;
        modo = separadorAlvo + 1;
    }
    else if (strcmp(argumentos, "Y") == 0)
    {
        eixo = AUX_ESP_Drone::EIXO_Y;
        modo = separadorAlvo + 1;
    }
    else if (strcmp(argumentos, "Z") == 0)
    {
        eixo = AUX_ESP_Drone::EIXO_Z;
        modo = separadorAlvo + 1;
    }
    else if (strcmp(argumentos, "ALT") == 0)
    {
        eixo = AUX_ESP_Drone::EIXO_ALT;
        modo = separadorAlvo + 1;
    }
    else
        *separadorAlvo = ','; // Older clients send REF,type,amplitude,period,offset.

    char *separadorModo = strchr(modo, ',');
    if (separadorModo == nullptr)
        return false;
    *separadorModo = '\0';

    uint8_t novoModo;
    if (strcmp(modo, "CONST") == 0) novoModo = 0;
    else if (strcmp(modo, "SENO") == 0) novoModo = 1;
    else if (strcmp(modo, "QUAD") == 0) novoModo = 2;
    else if (strcmp(modo, "TRI") == 0) novoModo = 3;
    else return false;

    float valores[3];
    const float limite = eixo == AUX_ESP_Drone::EIXO_ALT ? 10.0f : 45.0f;
    if (!parseCamposFloat(separadorModo + 1, valores, 3) ||
        valores[1] < 0.5f || valores[1] > 300.0f ||
        fabsf(valores[0]) + fabsf(valores[2]) > limite)
        return false;

    modoReferenciaGrafico = novoModo;
    eixoReferenciaGrafico = eixo;
    amplitudeReferenciaGrafico = valores[0];
    periodoReferenciaGrafico = valores[1];
    offsetReferenciaGrafico = valores[2];
    inicioReferenciaGraficoMs = millis();
    referenciaGraficoAtiva = true;
    return true;
}

float AUX_ESP_WiFi::valorReferenciaGrafico() const
{
    if (!referenciaGraficoAtiva)
        return roll_ref;

    const float fase = 6.28318530718f *
                       ((millis() - inicioReferenciaGraficoMs) * 0.001f) /
                       periodoReferenciaGrafico;
    float forma = 0.0f;
    if (modoReferenciaGrafico == 1)
        forma = sinf(fase);
    else if (modoReferenciaGrafico == 2)
        forma = sinf(fase) >= 0.0f ? 1.0f : -1.0f;
    else if (modoReferenciaGrafico == 3)
        forma = 0.63661977236f * asinf(sinf(fase));
    return offsetReferenciaGrafico + amplitudeReferenciaGrafico * forma;
}

void AUX_ESP_WiFi::processar_comando_tcp()
{
    String cmd = internet.internet_receber();
    cmd.trim();
    if (cmd.length() == 0)
        return;

    ++linhasTcpRecebidas;
    bool aceito = false;
    if (cmd == "DISARM")
    {
        comandoClienteValido = false;
        roll_ref = pitch_ref = yaw_ref = throttle_ref = 0.0f;
        referenciaGraficoAtiva = false;
        calibracaoMagPendente = false;
        drone.receberComando(0.0f, 0.0f, 0.0f, 0.0f, false, false);
        aceito = true;
    }
    else if (cmd == "CAL_MAG")
    {
        calibracaoMagPendente = true;
        tempoPedidoCalibracaoMagMs = millis();
        drone.obterTelemetria(telemetria);
        statusMagNoPedido = telemetria[10];
        aceito = true;
    }
    else if (cmd == "REF_OFF")
    {
        referenciaGraficoAtiva = false;
        aceito = true;
    }
    else if (cmd.startsWith("MODE,"))
        aceito = parseModoPID(cmd);
    else if (cmd.startsWith("PID,"))
        aceito = parseConfiguracaoPID(cmd);
    else if (cmd.startsWith("REF,"))
        aceito = parseReferenciaGrafico(cmd);
    else
        aceito = parseComando(cmd);

    if (aceito)
        ++linhasTcpAceitas;
    else
        ++linhasTcpRejeitadas;
}

void AUX_ESP_WiFi::enviarComando()
{
    const unsigned long agoraMs = millis();
    if (agoraMs - tempoEnvioComandoMs < 20)
        return;
    tempoEnvioComandoMs = agoraMs;

    if (pidConfiguracaoPendente &&
        drone.configurarPID(kpPendente, kiPendente, kdPendente, eixoPIDPendente))
        pidConfiguracaoPendente = false;

    // Hold the last valid setpoint while this TCP session remains active.
    // A quiet/stalled controller sample is not an explicit disarm request.
    const bool controleDisponivel = cliente_ok() && comandoClienteValido;
    if (!controleDisponivel)
    {
        roll_ref = 0.0f;
        pitch_ref = 0.0f;
        yaw_ref = 0.0f;
        throttle_ref = 0.0f;
    }

    const bool referenciaAtiva = controleDisponivel && referenciaGraficoAtiva;
    drone.configurarReferenciaGrafico(
        referenciaAtiva, eixoReferenciaGrafico,
        referenciaAtiva ? valorReferenciaGrafico() : 0.0f);
    drone.receberComando(controleDisponivel ? roll_ref : 0.0f,
                         controleDisponivel ? pitch_ref : 0.0f,
                         controleDisponivel ? yaw_ref : 0.0f,
                         controleDisponivel ? throttle_ref : 0.0f,
                         controleDisponivel, calibracaoMagPendente);
}

void AUX_ESP_WiFi::processarTelemetria()
{
    drone.obterTelemetria(telemetria);
    if (calibracaoMagPendente &&
        (telemetria[10] == 1.0f ||
         ((telemetria[10] == 3.0f || telemetria[10] == 4.0f || telemetria[10] == 5.0f) &&
          telemetria[10] != statusMagNoPedido) ||
         millis() - tempoPedidoCalibracaoMagMs > 2000))
        calibracaoMagPendente = false;
}

void AUX_ESP_WiFi::enviarTelemetriaWiFi()
{
    const unsigned long agoraMs = millis();
    if (agoraMs - tempoTelemetriaMs < 100)
        return;
    tempoTelemetriaMs = agoraMs;

    char msg[250];
    // TCP frame: 10 flight values, ready, link health, flight state, mag status and progress.
    snprintf(msg, sizeof(msg),
             "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.0f,%.0f,%.0f,%.0f,%d,%d,%u,%.0f,%.1f",
             telemetria[0], telemetria[1], telemetria[2], telemetria[3],
             telemetria[4], telemetria[5], telemetria[6], telemetria[7],
             telemetria[8], telemetria[9],
             drone.estadoAtual() != AUX_ESP_Drone::DESLIGADO ? 1 : 0,
             drone.telemetriaOk() ? 1 : 0,
             static_cast<unsigned>(drone.estadoAtual()),
             telemetria[10], telemetria[11]);
    internet.internet_enviar(msg);
}

void AUX_ESP_WiFi::debug_serial()
{
    if (millis() - tempoUltimoDebugMs < 1000)
        return;
    tempoUltimoDebugMs = millis();

    Serial.printf("[ESP32] wifi=%d tcp=%d cmdFresh=%d cmdHeld=%d state=%u tcpLines=%lu/%lu/%lu\n",
                  WiFi.status() == WL_CONNECTED,
                  cliente_ok(), comando_ok(), cliente_ok() && comandoClienteValido,
                  static_cast<unsigned>(drone.estadoAtual()),
                  static_cast<unsigned long>(linhasTcpRecebidas),
                  static_cast<unsigned long>(linhasTcpAceitas),
                  static_cast<unsigned long>(linhasTcpRejeitadas));
}

void AUX_ESP_WiFi::rodar()
{
    verificar_sessao();
    processar_comando_tcp();
    enviarComando();
    processarTelemetria();
    enviarTelemetriaWiFi();
    debug_serial();
    delay(1);
}
