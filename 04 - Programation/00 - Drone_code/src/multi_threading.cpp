#include <Arduino.h>
#include "config.h"
#include "multi_threading.h"
#include "pixhawk_driver.h"
#include "esp_now_driver.h"
#include "drone_data.h"
#include "console_driver.h"
#include "uwb_driver.h"

// ---------- Paramètres ----------
static constexpr uint32_t UWB_PERIOD_MS  = 50;          // 20 Hz
static constexpr uint32_t COMM_PERIOD_MS = 50;          // 20 Hz
static constexpr uint32_t PIXHAWK_PERIOD_MS = 50;       // 20 Hz
static constexpr uint32_t PIX_TIMEOUT_MS    = 2000;

static constexpr int CORE_UWB  = 1;
static constexpr int CORE_COMM = 0;
static constexpr int CORE_PIXHAWK = 0;
static constexpr int CORE_CORR = 0;


// ---------- Tâche UWB + Filtre + Correction (Core 1) ----------
static void taskUwb(void *arg) {
  for (;;) {
    uwb_update();
    scheduler_update();

    uint8_t from;
    float raw;
    while (uwb_get_distance(&from, &raw)) {   
      drone_set_uwb(from, raw);
    }

    vTaskDelay(1);  
  }
}

static void taskComm(void *arg) {
  TickType_t last = xTaskGetTickCount();

  for (;;) {
    GPS gps;  Speed speed;  Altitude z;  Attitude att;
    float d[3] = {0, 0, 0};

    //bool ok = drones_get_GPS(DRONE_ID, &gps)
    //       && drones_get_speed(DRONE_ID, &speed)
    //       && drones_get_altitude(DRONE_ID, &z);
    //drones_get_attitude(DRONE_ID, &att);

    drones_get_GPS(DRONE_ID, &gps);
    drones_get_speed(DRONE_ID, &speed);
    drones_get_altitude(DRONE_ID, &z);
    drones_get_attitude(DRONE_ID, &att);
    drones_get_uwb(d); 
    //const char *result = ok ? "true" : "false";
    //say (result);
    //if (ok) {
      send2all(d[0], d[1], d[2], z, att, gps, speed);
    //}

    vTaskDelayUntil(&last, pdMS_TO_TICKS(COMM_PERIOD_MS));
  }
}

static void taskPixhawk(void *arg) {
  TickType_t last = xTaskGetTickCount();
  bool wasConnected = false;
  uint32_t lastWarn = 0;

  for (;;) {
    pixhawk_update();
    console_update();  

    Attitude att{};  GPS gps{};  Speed speed{};  Altitude z{};
    if (pixhawk_get_attitude(&att)) drone_set_attitude(att);
    if (pixhawk_get_gps(&gps))      drone_set_GPS(gps);
    if (pixhawk_get_speed(&speed))  drone_set_speed(speed);
    if (pixhawk_get_altitude(&z))   drone_set_altitude(z);

    bool c = pixhawk_connected();
    if (c != wasConnected && millis() - lastWarn > 1000) {
      lastWarn = millis();
      say(c ? "Pixhawk connecte" : "Pixhawk: liaison perdue");
    }
    wasConnected = c;

    vTaskDelayUntil(&last, pdMS_TO_TICKS(5));
  }
}

static void taskCorrection(void *arg) {
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    //correction_step();
    vTaskDelayUntil(&last, pdMS_TO_TICKS(UWB_PERIOD_MS)); // ex. 50 ms
  }
}

void multitache_start() {
  //xTaskCreatePinnedToCore(taskCorrection, "corr", 4096, nullptr, 1, nullptr, CORE_CORR);
  xTaskCreatePinnedToCore(taskUwb,  "uwb",  4096, nullptr, 3, nullptr, CORE_UWB);
  xTaskCreatePinnedToCore(taskComm, "comm", 4096, nullptr, 2, nullptr, CORE_COMM);
  xTaskCreatePinnedToCore(taskPixhawk, "pix", 4096, nullptr, 2, nullptr, CORE_PIXHAWK);
}