// ---------------------------------------------
// ---------------- Desciption -----------------
//----------------------------------------------
//Gestion du protocol de communication
//Initialise, permet l'envoyer de donnés, gères les packages
//----------------------------------------------
#include "esp_now_driver.h"
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "config.h"
#include "console_driver.h"
#include "pixhawk_driver.h"
#include <stddef.h>
#include "drone_data.h"


// Raccourci : Drone courant = drone ou on upload le code 
/*
Drone 1 (UWB_1) => ID = 1 & MAC = 0xCC, 0xDB, 0xA7, 0x06, 0x8E, 0x08
Drone 2 (UWB_2) => ID = 2 & MAC = 0xCC, 0xDB, 0xA7, 0x07, 0xB9, 0x78 
Drone 3 (UWB_3) => ID = 3 & MAC = 0x0C, 0xB8, 0x15, 0x6D, 0x5C, 0x30
Base (UWB_5) => ID = 5 & MAC = 0xCC, 0xDB, 0xA7, 0x07, 0x15, 0x50
*/

static uint8_t BCAST[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};
static uint8_t BASE_MAC[6] = {0xCC, 0xDB, 0xA7, 0x07, 0x15, 0x50}; 
// Commenté la ligne correspond au drone courant
static uint8_t D1_MAC[6] = {0xCC, 0xDB, 0xA7, 0x06, 0x8E, 0x08}; 
//static uint8_t D2_MAC[6] = {0xCC, 0xDB, 0xA7, 0x07, 0xB9, 0x78}; (A reactiver quand on repasse en 3 drone)
static uint8_t D2_MAC[6] = {0x0C, 0xB8, 0x15, 0x6D, 0x5C, 0x30};
static uint8_t D3_MAC[6] = {0x0C, 0xB8, 0x15, 0x6D, 0x5C, 0x30}; 
static uint8_t D4_MAC[6] = {0x0C, 0xB8, 0x15, 0x6D, 0x4E, 0x74}; 

static uint16_t s_seq = 0;

// ---------------------------------------------
// ----- OnRecv (Active quand message reçu) ----
//----------------------------------------------
static void onRecv(const uint8_t* mac, const uint8_t* data, int len) {
  if (len == sizeof(Pkt)) {
    Pkt p;
    memcpy(&p, data, sizeof(p));
    drones_data_population(p);
  }

  if (len == sizeof(Pkt_base)) {
    Pkt_base p;
    memcpy(&p, data, sizeof(p));
    process_order(p.commande, p.arg,p.arg2);
  }
}

bool initcom() {
  
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);

  //On vérifie que c'est bien lancé 
  if (esp_now_init() != ESP_OK) {
    return false; 
  }

  esp_now_peer_info_t peer = {};
  peer.channel = CHANNEL;
  peer.encrypt = false;

  memcpy(peer.peer_addr, BCAST, 6); // Copier dans peer.peer_addr un tableau 
  esp_now_add_peer(&peer);
  memcpy(peer.peer_addr, BASE_MAC, 6);
  esp_now_add_peer(&peer);
  memcpy(peer.peer_addr, D1_MAC, 6); 
  esp_now_add_peer(&peer);
  memcpy(peer.peer_addr, D2_MAC, 6);
  esp_now_add_peer(&peer);
  memcpy(peer.peer_addr, D3_MAC, 6);
  esp_now_add_peer(&peer);
  memcpy(peer.peer_addr, D4_MAC, 6);
  esp_now_add_peer(&peer);

  // On appelle OnRecv quand message reçu
  esp_now_register_recv_cb(onRecv);
  return true; 
}
// ---------------------------------------------
// ------------ Envoie de TELEM ----------------
//----------------------------------------------
void send2drone(uint8_t id, float d1,float d2,float d3, Altitude z, const Attitude& a, const GPS& gps,const Speed& speed) {
    Pkt p = {};
    p.type = PKT_TELEM;
    p.id   = DRONE_ID;
    p.t_ms = millis();
    p.d1 = d1;  p.d2 = d2;  p.d3 = d3;
    p.z = z;
    p.a = a;  p.gps = gps; p.speed= speed;

switch (id) {
    case 1:
      esp_now_send(D1_MAC, (uint8_t*)&p, sizeof(p));
      break;
    case 2:
      esp_now_send(D2_MAC, (uint8_t*)&p, sizeof(p));
      break;
    case 3:
      esp_now_send(D3_MAC, (uint8_t*)&p, sizeof(p));
      break;
}
}

void send2base(float d1,float d2,float d3, Altitude z, const Attitude& a, const GPS& gps,const Speed& speed) {
    Pkt p = {};
    p.type = PKT_TELEM;
    p.id   = DRONE_ID;
    p.t_ms = millis();
    p.d1 = d1;  p.d2 = d2;  p.d3 = d3;
    p.z = z;
    p.a = a;  p.gps = gps; p.speed= speed;
    esp_now_send(BASE_MAC, (uint8_t*)&p, sizeof(p));
}

void send2all(float d1,float d2,float d3, Altitude z, const Attitude& a, const GPS& gps,const Speed& speed) {
    Pkt p = {};
    p.type = PKT_TELEM;
    p.id   = DRONE_ID;
    p.t_ms = millis();
    p.d1 = d1;  p.d2 = d2;  p.d3 = d3;
    p.z = z;
    p.a = a;  p.gps = gps; p.speed= speed;
    p.seq = s_seq++;
  esp_now_send(BCAST, (uint8_t*)&p, sizeof(p));
}


// ---------------------------------------------
// -------- Envoie de retour Console -----------
//----------------------------------------------
void send_msg2base(const char* msg) {
    Pkt_console p = {};
    p.type = PKT_CONSOLE;
    p.id   = DRONE_ID;
    p.t_ms = millis();
    strncpy(p.msg, msg, sizeof(p.msg) - 1);       
    esp_now_send(BASE_MAC, (uint8_t*)&p, sizeof(p));
}


