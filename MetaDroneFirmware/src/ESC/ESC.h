#ifndef META_DRONE_ESC_H
#define META_DRONE_ESC_H

#include <Arduino.h>
#include <ESP32Servo.h>
#include <esc_range.h>

#if !defined(ARDUINO_ARCH_ESP32)
#error "This firmware targets only the ESP32 DOIT DevKit V1."
#endif

// DOIT ESP32 DevKit V1 motor outputs documented in CHECARhardware.txt.
#define PINO_M1 32
#define PINO_M2 27
#define PINO_M3 33
#define PINO_M4 25

#define ESC_FREQ_HZ 50
#define ESC_ARM_WAIT_MS 8000
// ESC_MIN_US remains the arm/disarm pulse. Flight/PID output uses a
// per-motor minimum because GPIO27 / Motor 2 and GPIO33 / Motor 3 have lower tested floors.

class ESC_ESP32
{
public:
  bool armarESC()
  {
    const int pinos[4] = {PINO_M1, PINO_M2, PINO_M3, PINO_M4};

    // GPIO26 was the previous M2 signal pin. Keep it undriven after reassignment.
    pinMode(26, INPUT_PULLDOWN);

    // Set safe low levels before PWM takes ownership of the signal pins.
    // In particular, do not use a boot-strapping pin for an ESC signal.
    for (uint8_t i = 0; i < 4; ++i)
    {
      pinMode(pinos[i], OUTPUT);
      digitalWrite(pinos[i], LOW);
    }

    for (uint8_t i = 0; i < 4; ++i)
    {
      motores_pwm[i].setPeriodHertz(ESC_FREQ_HZ);
      motores_pwm[i].attach(pinos[i], ESC_MIN_US, ESC_MAX_US);
      if (!motores_pwm[i].attached())
      {
        for (uint8_t j = 0; j < 4; ++j)
          motores_pwm[j].detach();
        armamentoIniciado = false;
        return false;
      }
      motores_pwm[i].writeMicroseconds(ESC_MIN_US);
    }

    // Reassert the minimum after all four channels are attached. Keep this
    // pulse throughout sensor setup and the ESC's startup/arming interval.
    for (uint8_t i = 0; i < 4; ++i)
      motores_pwm[i].writeMicroseconds(ESC_MIN_US);

    inicioArmamentoMs = millis();
    armamentoIniciado = true;
    return true;
  }

  bool prontoParaControle() const
  {
    return armamentoIniciado && millis() - inicioArmamentoMs >= ESC_ARM_WAIT_MS;
  }

  void parar()
  {
    for (uint8_t i = 0; i < 4; ++i)
      if (motores_pwm[i].attached())
        motores_pwm[i].writeMicroseconds(ESC_MIN_US);
  }

  void ESCRodar(int m1, int m2, int m3, int m4,
                int minimoM1Us = ESC_MIN_US,
                int minimoM2Us = ESC_MIN_US,
                int minimoM3Us = ESC_MIN_US,
                int minimoM4Us = ESC_MIN_US)
  {
    if (!prontoParaControle())
    {
      parar();
      return;
    }

    const int minimos[4] = {
      constrain(minimoM1Us, ESC_MIN_US, ESC_MAX_US),
      constrain(minimoM2Us, ESC_MIN_US, ESC_MAX_US),
      constrain(minimoM3Us, ESC_MIN_US, ESC_MAX_US),
      constrain(minimoM4Us, ESC_MIN_US, ESC_MAX_US)
    };
    const int saidas[4] = {m1, m2, m3, m4};
    for (uint8_t i = 0; i < 4; ++i)
      motores_pwm[i].writeMicroseconds(constrain(saidas[i], minimos[i], ESC_MAX_US));
  }

private:
  Servo motores_pwm[4];
  bool armamentoIniciado = false;
  unsigned long inicioArmamentoMs = 0;
};

#endif
