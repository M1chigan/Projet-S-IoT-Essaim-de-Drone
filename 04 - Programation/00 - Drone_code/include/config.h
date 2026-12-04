#pragma once
#include "drone_data.h"
#include <stdint.h>


//Drone ID : Représentent l'identifiant du drone 
<<<<<<< Updated upstream
constexpr uint8_t DRONE_ID   = 2;  
constexpr uint8_t DRONE_COUNT   = 2;  
constexpr uint8_t UWB_MAX_DRONES = DRONE_COUNT;

=======
constexpr uint8_t DRONE_ID   = 1;  
constexpr uint8_t DRONE_COUNT   = 2;  
static constexpr uint8_t LEADER_ID = 1;
>>>>>>> Stashed changes
//TSSYD définie par le pixhawk (1 pour tout le monde)
#define TARGET_SYSID  1
#define OUR_SYSID     1

//0 = réel / 1 = Simulation 
#define SIM_MODE 0
#define SIM_SYSID 200  

//Baudrate
#if SIM_MODE
const uint32_t PIXHAWK_BAUDRATE = 115200; //Baudrate de simulation
#else
const uint32_t PIXHAWK_BAUDRATE = 57600; //Baudrate d'opération du drone 
#endif

//Constante de max speed utilisé dans l'innovation Gate Filter
constexpr float max_speed = 6; 
//Début du correcteur 
#define LAUNCH     0
//----------------------------------------------
// ------------ Gestion des PIN ----------------
//----------------------------------------------
//Pin de gestion de l'UWB trouvé dans la datasheet Fablabs
constexpr uint8_t UWB_PIN_SCK  = 18;
constexpr uint8_t UWB_PIN_MISO = 19;
constexpr uint8_t UWB_PIN_MOSI = 23;
constexpr uint8_t UWB_PIN_SS   = 4;
constexpr uint8_t UWB_PIN_RST  = 27;
constexpr uint8_t UWB_PIN_IRQ  = 34;

//Sortie RX et TX de l'ESP32 pour le pixhawk4
constexpr int8_t  PIXHAWK_RX_PIN   = 21;
constexpr int8_t  PIXHAWK_TX_PIN   = 22; 
//Connecter RX sur TX_pixhawk et TX sur RX_pixhawk

// ---------- Réglages du Channel wifi  ----------
const uint8_t  CHANNEL     = 1;
//------------------------------------------------



