#ifndef AUX_ESP_WIFI_H
#define AUX_ESP_WIFI_H

#include <Arduino.h>

#include <INTERNET_ESP.h>
#include "../_AUX_ESP_Drone/auxiliar2ESP.h"

class AUX_ESP_WiFi
{
public:
    explicit AUX_ESP_WiFi(AUX_ESP_Drone &drone);

    void iniciar();
    void rodar();
    void debug_serial();

private:
    bool cliente_ok();
    bool comando_ok();
    void verificar_sessao();
    void processar_comando_tcp();
    void enviarComando();
    void processarTelemetria();
    void enviarTelemetriaWiFi();
    bool parseComando(const String &cmd);
    bool parseConfiguracaoPID(const String &cmd);
    bool parseModoPID(const String &cmd);
    bool parseReferenciaGrafico(const String &cmd);
    bool parseCamposFloat(char *cursor, float *valores, uint8_t quantidade) const;
    float valorReferenciaGrafico() const;

    static constexpr unsigned long TEMPO_MAX_COMANDO = 250;

    AUX_ESP_Drone &drone;
    INTERNET_ESP_H internet;

    float roll_ref = 0.0f;
    float pitch_ref = 0.0f;
    float yaw_ref = 0.0f;
    float throttle_ref = 0.0f;
    float telemetria[12] = {0};

    unsigned long tempoUltimoComandoMs = 0;
    unsigned long tempoEnvioComandoMs = 0;
    unsigned long tempoTelemetriaMs = 0;
    unsigned long tempoPedidoCalibracaoMagMs = 0;
    unsigned long tempoUltimoDebugMs = 0;
    uint32_t ultimaSessaoCliente = 0;
    uint32_t linhasTcpRecebidas = 0;
    uint32_t linhasTcpAceitas = 0;
    uint32_t linhasTcpRejeitadas = 0;

    float kpPendente = 0.0f;
    float kiPendente = 0.0f;
    float kdPendente = 0.0f;
    float statusMagNoPedido = 0.0f;
    AUX_ESP_Drone::EixoPID eixoPIDPendente = AUX_ESP_Drone::EIXO_TODOS;
    AUX_ESP_Drone::EixoPID eixoReferenciaGrafico = AUX_ESP_Drone::EIXO_X;

    uint8_t modoReferenciaGrafico = 0;
    float amplitudeReferenciaGrafico = 0.0f;
    float periodoReferenciaGrafico = 1.0f;
    float offsetReferenciaGrafico = 0.0f;
    unsigned long inicioReferenciaGraficoMs = 0;

    bool clienteConectadoAnterior = false;
    bool comandoClienteValido = false;
    bool calibracaoMagPendente = false;
    bool pidConfiguracaoPendente = false;
    bool referenciaGraficoAtiva = false;
};

#endif
