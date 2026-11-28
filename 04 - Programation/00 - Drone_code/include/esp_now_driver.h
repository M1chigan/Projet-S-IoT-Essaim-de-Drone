#pragma once
#include <Arduino.h>
#include "pixhawk_driver.h"
#include <stdint.h>

//----------------------------------------------
// --------------- Variables -------------------
//----------------------------------------------
//Tableaux de correspondances des trame possible pour un chiffre pour faciliter les usages
enum : uint8_t { PKT_TELEM = 1, PKT_CONSOLE = 2 , PKT_ORDER = 3 };


//----------------------------------------------
// ----------- Fonction publiques --------------
//----------------------------------------------
bool initcom (); //Initialise la communications (WIFI STA,add_peer, init_ESPNOW)
void send2drone (uint8_t id, float d,float z,Attitude a, GPS gps); //Envoie des données TELEMETRIQUE aux drones 'id'  
void send2base(float d, float z, const Attitude& a, const GPS& gps); //Envoie des données TELEMETRIQUE à la base (UWB5)
void send_msg2base(const char* msg); //Envoie des retours d'ordre à la base (UWB5)
void send2all(float d,float z,Attitude a, GPS gps); //Envoie des données TELEMETRIQUE à tous les UWB 
