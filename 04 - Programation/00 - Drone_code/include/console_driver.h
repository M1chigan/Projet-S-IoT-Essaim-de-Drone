#pragma once
#include <Arduino.h>



//----------------------------------------------
// ------------ Lexique de console -------------
//---------------------------------------------- 
//Définitions des modes de commandes (pour lecture et traitement)
#define CMD_STATUS  1
#define CMD_MODE    2
#define CMD_TAKEOFF 3
#define CMD_ARM     4
#define CMD_GO      5
#define CMD_PARAM   6
<<<<<<< Updated upstream
#define CMD_LAUNCH  7
=======
#define CMD_FOLLOW_START 7
#define CMD_FOLLOW_STOP  8
>>>>>>> Stashed changes

uint8_t LAUNCH =0;
//----------------------------------------------
// ----------------- Package -------------------
//----------------------------------------------
//Format des communications d'un retour d'information à la base
struct __attribute__((packed)) Pkt_console {
  uint8_t  type;       // PKT_CONSOLE (1 octect)
  uint8_t  id;         // Identifiant (1 octect)
  uint32_t t_ms;       // Timestamp (4 octects)
  char     msg[150];    // texte terminé par '\0' (150 octects)
};         

//----------------------------------------------
// ----------- Fonction publiques --------------
//----------------------------------------------
void process_order(uint8_t commande, float arg,float arg2); //Fonction qui traite l'information après reconnaissance du format "Plt_Console"
void console_update(); //Vérifie l'ACK des commande et les réponses du pixhawk et les renvoie à la base 
void say(const char* fmt, ...); //Fonction de formatage des informations dans la tram "Pkt_Console" puis envoie des données à celle-ci
