#include <Arduino.h>
#include <ESP32Servo.h>

#include "../flight/auxiliar2ESP.h"
#include "../connectivity/auxiliar1ESP.h"

AUX_ESP_Drone firmwareDrone;
AUX_ESP_WiFi firmwareWiFi(firmwareDrone);

void setup()
{
    Serial.begin(115200);

    // ESP32Servo needs the LEDC timers allocated before attaching four ESCs.
    for (uint8_t timer = 0; timer < 4; ++timer)
        ESP32PWM::allocateTimer(timer);

    firmwareDrone.iniciar();
    firmwareWiFi.iniciar();
}

void loop()
{
    firmwareWiFi.rodar();
    firmwareDrone.rodar();
}
