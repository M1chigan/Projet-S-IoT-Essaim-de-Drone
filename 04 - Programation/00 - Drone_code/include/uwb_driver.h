#pragma once
#include <stdint.h>



//Fixe le max de drone pour le TDMA
constexpr uint8_t UWB_MAX_DRONES = 3;



// ---------------------------------------------
// ----------- Fonction publiques --------------
//----------------------------------------------
bool initUWB(); //Initialise l'UWB (Antenne, PIN, ID personelle)
void uwb_update(); //Fonction qui lance le début des mesures
bool uwb_start_ranging(); //Fonction qui débute l'émission des données
bool uwb_is_idle(); // Obtenir l'état d'occupation du drone (Occupé ou non)
uint8_t uwb_last_initiator(); //Obtenir le dernir drone qui a émit
uint32_t uwb_ms_since_activity(); //Obtenir le dernier temps d'émissions
bool uwb_get_distance(uint8_t* from_id, float* d); //Obtenir la dernière distance mesurée 
void scheduler_update(); //Fonction principale qui lance le protcole de mesure (Occupation ? => Son tour ? => Début du ranging)
