#include <Arduino.h>
#include "config.h"
#include "multi_threading.h"
#include "pixhawk_driver.h"
#include "esp_now_driver.h"
#include "drone_data.h"
#include "console_driver.h"
#include "uwb_driver.h"
#include "follower.h"

// ---------- Paramètres ----------
static constexpr uint32_t UWB_PERIOD_MS  = 50;          // 20 Hz
static constexpr uint32_t COMM_PERIOD_MS = 50;          // 20 Hz
static constexpr uint32_t PIXHAWK_PERIOD_MS = 50;       // 20 Hz
static constexpr uint32_t CORR_PERIOD_MS = 50;      // 20 Hz
static constexpr uint32_t PIX_TIMEOUT_MS    = 2000;
static constexpr uint8_t  MODE_GUIDED    = 4;        // custom_mode ArduCopter
static constexpr bool     FOLLOW_DRYRUN  = true;     // true : calcule et rapporte, N'ENVOIE RIEN au Pixhawk
                                                     // à passer à false seulement après l'essai à blanc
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
// ---------- Demande de démarrage / d'arrêt (appelée depuis process_order) ----------
// r = 1 : démarrer à d mètres derrière le leader ; r = 2 : arrêter
static volatile int   s_follow_req = 0;
static volatile float s_follow_d   = 5.0f;
void follow_request(int r, float d) { s_follow_d = d; s_follow_req = r; }
 
// ---------- Tâche de correction ----------
static void taskCorrection(void *arg) {
  TickType_t last = xTaskGetTickCount();
  float    yaw_last = 0.0f;       // dernier cap commandé (sert au freinage)
  uint32_t t_rep = 0;
 
  for (;;) {
    if (DRONE_ID != LEADER_ID) {                         // le leader ne suit personne
 
      // 1) Sortie de GUIDED ou désarmement : on arrête tout, sans rien envoyer
      if (!pixhawk_armed() || pixhawk_mode() != MODE_GUIDED) {
        if (follower_active()) follower_stop();
        s_follow_req = 0;                                // une demande en attente est annulée
 
      } else {
        // 2) Demandes reçues de la base
        int req = s_follow_req;
        s_follow_req = 0;
        if (req == 1 && !follower_active()) {
          if (follower_begin(s_follow_d)) {
            Attitude att;                                // cap de départ = cap actuel du suiveur
            if (drones_get_attitude(DRONE_ID, &att)) yaw_last = att.yaw;
            send_msg2base("FO start");
          } else {
            send_msg2base("FO refus: donnees manquantes");
          }
        } else if (req == 2 && follower_active()) {
          follower_stop();
          if (!FOLLOW_DRYRUN) set_velocity_ned(0, 0, 0, yaw_last);
          send_msg2base("FO stop");
        }
 
        // 3) Calcul et envoi
        if (follower_active()) {
          Output o;
          bool ok = follower_update(&o);
          if (ok) {
            yaw_last = o.yaw_cmd;
            if (!FOLLOW_DRYRUN) set_velocity_ned(o.u.x, o.u.y, 0.0f, o.yaw_cmd);
          } else {
            if (!FOLLOW_DRYRUN) set_velocity_ned(0, 0, 0, yaw_last);   // données périmées : freinage
          }
 
          // 4) Rapport à la base, 2 fois par seconde
          uint32_t now = millis();
          if (now - t_rep > 500) {
            t_rep = now;
            char b[64];
            if (ok) snprintf(b, sizeof(b), "FO u=%.2f,%.2f a=%.1f,%.1f f=%u",
                             o.u.x, o.u.y, o.a.x, o.a.y, (unsigned)o.flags);
            else    snprintf(b, sizeof(b), "FO PERIME freinage");
            send_msg2base(b);
          }
        }
      }
    }
    vTaskDelayUntil(&last, pdMS_TO_TICKS(CORR_PERIOD_MS));
  }
}










void multitache_start() {
  xTaskCreatePinnedToCore(taskCorrection, "corr", 6144, nullptr, 1, nullptr, CORE_CORR);
  xTaskCreatePinnedToCore(taskUwb,  "uwb",  4096, nullptr, 3, nullptr, CORE_UWB);
  xTaskCreatePinnedToCore(taskComm, "comm", 4096, nullptr, 2, nullptr, CORE_COMM);
  xTaskCreatePinnedToCore(taskPixhawk, "pix", 4096, nullptr, 2, nullptr, CORE_PIXHAWK);
}