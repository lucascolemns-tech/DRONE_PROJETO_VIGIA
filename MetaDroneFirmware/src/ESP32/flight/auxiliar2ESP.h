#ifndef AUX_ESP_DRONE_H
#define AUX_ESP_DRONE_H

#include <Arduino.h>
#include <Wire.h>

#include <BMP.h>
#include <ESC.h>
#include <Hmc5883l.h>
#include <KALMAN.h>
#include <MPU.h>
#include <PID.h>

class AUX_ESP_Drone
{
public:
    enum EstadoVoo : uint8_t { DESLIGADO, PRONTO, VOANDO };
    enum EixoPID : uint8_t { EIXO_X, EIXO_Y, EIXO_Z, EIXO_ALT, EIXO_TODOS };

    AUX_ESP_Drone();
    void iniciar();
    void rodar();

    // AUX1 supplies the current valid/held TCP setpoint to the flight controller.
    void receberComando(float roll, float pitch, float yaw, float throttle,
                        bool comandoDisponivel, bool calibrarMag);
    bool configurarPID(float kp, float ki, float kd, EixoPID eixo);
    bool configurarModoPID(bool calibracao, EixoPID eixo, bool altitudeAtiva);
    void configurarReferenciaGrafico(bool ativa, EixoPID eixo, float valor);

    // 10 flight values followed by magnetometer status and calibration progress.
    void obterTelemetria(float dados[12]) const;
    bool telemetriaOk() const;
    EstadoVoo estadoAtual() const { return estado; }

private:
    float altitude_barometrica_relativa(float pressaoPa);
    bool mag_requisito_ok() const;
    bool mag_voo_ok() const;
    bool mag_calibrando() const;
    bool pode_ficar_pronto() const;
    bool bmp_init();
    void sensores_init();
    void pid_init();
    void sensores_ler();
    void kalman_atualizar(float dt);
    bool verificar_queda();
    void motores_escrever();
    void tentar_reconectar();
    void indicarEtapaSetup(uint8_t etapa);

    static constexpr unsigned long TEMPO_MAX_COMANDO = 250;
    static constexpr float THROTTLE_NEUTRAL_MAX = 0.02f;
    static constexpr float THROTTLE_MIN_ARM = 0.15f;
    static constexpr float FILTRO_PRESSAO_ALPHA = 0.25f;
    static constexpr float FILTRO_REFERENCIA_SOLO_ALPHA = 0.02f;
    static constexpr float TAXA_VARIACAO_THROTTLE_US_S = 1000.0f;

    MPU6500 mpu;
    PID pid;
    ESC_ESP32 esc;
    BMP bmp;
    KALMAN_LINEAR kf;
    MAG_SENSOR magnetometro;

    EstadoVoo estado = DESLIGADO;
    float roll_ref = 0.0f;
    float pitch_ref = 0.0f;
    float yaw_ref = 0.0f;
    float throttle_ref = 0.0f;
    float yaw_alvo = 0.0f;
    float throttle_atual_us = ESC_MIN_US;
    float pressao_referencia_pa = 0.0f;
    float pressao_filtrada_pa = 0.0f;
    int motoresSaidaUs[4] = {ESC_MIN_US, ESC_MIN_US, ESC_MIN_US, ESC_MIN_US};

    unsigned long tempoAnteriorUs = 0;
    unsigned long tempoNeutroMs = 0;
    unsigned long tempoBMPMs = 0;
    unsigned long tempoMagUs = 0;
    unsigned long tempoMagValidoMs = 0;
    unsigned long tempoMpuValidoMs = 0;
    unsigned long tempoPIDMs = 0;
    unsigned long tempoComandoMs = 0;
    unsigned long tempoRetryMs = 0;
    unsigned long tempoUltimoTelemetryMs = 0;

    uint8_t falhasMag = 0;
    bool esc_pronto = false;
    bool mpu_pronto = false;
    bool bmp_pronto = false;
    bool mag_pronto = false;
    bool mag_amostra_valida = false;
    bool comando_valido = false;
    bool calibracao_mag_anterior = false;
    bool temporizando_neutro = false;
    bool neutro_armar_confirmado = false;
    bool pressao_filtrada_pronta = false;
    bool modoCalibracaoPID = false;
    EixoPID eixoCalibracaoPID = EIXO_X;
    bool altitudePIDAtiva = false;
    bool referenciaGraficoAtiva = false;
    EixoPID eixoReferenciaGrafico = EIXO_X;
    float valorReferenciaGrafico = 0.0f;

    double kpX = 5.0, kiX = 0.03, kdX = 0.8;
    double kpY = 5.0, kiY = 0.03, kdY = 0.8;
    double kpZ = 3.0, kiZ = 0.01, kdZ = 0.5;
    double kpAlt = 0.0, kiAlt = 0.0, kdAlt = 0.0;
};

#endif
