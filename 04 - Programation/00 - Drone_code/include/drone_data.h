#pragma once
#include <Arduino.h>
#include "pixhawk_driver.h"
#include <stdint.h>
#include "esp_now_driver.h"

//----------------------------------------------
// --------------- Variables -------------------
//----------------------------------------------
#define DRONE_TIMEOUT_MS   1000  // au-delà, les données sont considérées périmées



typedef struct {
    GPS      gps;
    Altitude altitude;
    Speed    speed;
    Altitude z;
    Attitude attitude;   // ajouté
    float    d[3];       // ajouté (d1,d2,d3 du paquet)
    uint32_t t_ms;       // timestamp du drone
    uint32_t last_ms;    // millis() local à la réception
    bool     valid;      // au moins un paquet reçu et pas expiré
} D1;

typedef D1 D2; //Créer une nouvelle struture D2 même que D1
typedef D1 D3; //Créer une nouvelle struture D3 même que D1

//----------------------------------------------
// ---------- Fonctions publiques --------------
//----------------------------------------------
void drones_data_population(Pkt p); //Permet de populer les variables d'état du drone


//---------------- Getter ---------------------
bool drones_get_speed(uint8_t id,Speed* speed); //Getter de la speed pour un drone spécifique
bool drones_get_attitude(uint8_t id,Attitude* att); //Getter de l'attitude pour un drone spécifique
bool drones_get_altitude(uint8_t id, Altitude* alt); //Getter de l'altitude pour un drone spécifique
bool drones_get_GPS(uint8_t id, GPS* gps); //Getter du GPS pour un drone spécifique
bool drones_get_uwb(float d[3]);//Getter des distance

//---------------- Setter ---------------------
bool drone_set_uwb(uint8_t id, float dist);
bool drone_set_GPS(const GPS &gps);
bool drone_set_attitude(const Attitude &att);
bool drone_set_altitude(const Altitude &alt);
bool drone_set_speed(const Speed &speed);

