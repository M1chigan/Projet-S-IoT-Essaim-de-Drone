#pragma once
#include <Arduino.h>
#include "pixhawk_driver.h"
#include <stdint.h>

//----------------------------------------------
// --------------- Variables -------------------
//----------------------------------------------
//Tableaux de correspondances des trame possible pour un chiffre pour faciliter les usages
enum : uint8_t { PKT_TELEM = 1, PKT_CONSOLE = 2 , PKT_ORDER = 3 };

//------------------------------------------------
//             Structure Trame
//------------------------------------------------
struct __attribute__((packed)) Pkt {
  uint8_t  type;      //PKT_TELEM
  uint8_t  id;
  uint32_t t_ms;
  float    d1,d2,d3;
  Attitude a;
  GPS      gps;
  Speed speed;
  Altitude z;
};


struct __attribute__((packed)) Pkt_base {
  uint8_t  type;       // PKT_ORDER
  uint8_t  id;        
  uint32_t t_ms;
  uint8_t  commande;
  float    arg, arg2;
};

//----------------------------------------------
// ----------- Fonction publiques --------------
//----------------------------------------------
bool initcom (); //Initialise la communications (WIFI STA,add_peer, init_ESPNOW)
void send2drone (uint8_t id, float d1,float d2,float d3, Altitude z, const Attitude& a, const GPS& gps,const Speed& speed); //Envoie des données TELEMETRIQUE aux drones 'id'  
void send2base(float d1,float d2,float d3, Altitude z, const Attitude& a, const GPS& gps,const Speed& speed); //Envoie des données TELEMETRIQUE à la base (UWB5)
void send2all(float d1,float d2,float d3,Altitude z, const Attitude& a, const GPS& gps,const Speed& speed); //Envoie des données TELEMETRIQUE à tous les UWB 
void send_msg2base(const char* msg); //Envoie des retours d'ordre à la base (UWB5)

