// Fichiers locaux
#include "config.h"
#include "filtre.h"
#include "pixhawk_driver.h"
#include "uwb_driver.h"
#include "esp_now_driver.h"
#include "console_driver.h"
#include "multi_threading.h"
// Librairies externes
#include <Arduino.h>
#include <HardwareSerial.h>



#if SIM_MODE
#define LOG(x)
#define LOGF(...)
#else
  #define LOG(x)    Serial.println(x)
  #define LOGF(...) Serial.printf(__VA_ARGS__)
#endif

void setup() {
#if !SIM_MODE
    Serial.begin(115200);          // logs USB (en simulation, c'est initMAVLINK qui ouvre Serial)
#endif

    if (!initMAVLINK()) { LOG("MAVLINK Down"); } else { LOG("MAVLINK UP"); }

    if (!initUWB()) {
        LOG("UWB KO (ID invalide)");
#if !SIM_MODE
        ESP.restart();
#endif
    }

    if (!initcom()) { LOG("ESP-NOW Down"); } else { LOG("ESP-NOW Up"); }

    say("Drone en ligne et pret !");

multitache_start(); 
}

void loop() {
    vTaskDelay(portMAX_DELAY); 
}
