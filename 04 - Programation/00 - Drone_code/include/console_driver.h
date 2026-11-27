#pragma once
#include <Arduino.h>



//----------------------------------------------
// ------------ Lexique de console -------------
//---------------------------------------------- 

#define CMD_STATUS  1
#define CMD_MODE    2
#define CMD_TAKEOFF 3
#define CMD_ARM     4
#define CMD_GO      5
#define CMD_PARAM   6

//----------------------------------------------
// ----------------- Package -------------------
//----------------------------------------------

struct __attribute__((packed)) Pkt_console {
  uint8_t  type;       // PKT_CONSOLE (1 octect)
  uint8_t  id;         // Identifiant (1 octect)
  uint32_t t_ms;       // Timestamp (4 octects)
  char     msg[150];    // texte terminé par '\0' (150 octects)
};         

//----------------------------------------------
// ----------- Fonction publiques --------------
//----------------------------------------------
void process_order(uint8_t commande, float arg,float arg2);
void console_update();
void say(const char* fmt, ...);