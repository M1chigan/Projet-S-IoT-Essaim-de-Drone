#pragma once
#include <stdint.h>

//----------------------------------------------
// --------------- Variables -------------------
//----------------------------------------------
//Structure d'information pour traitement du NLOS Power
typedef struct {
    float firstPathPower; 
    float receivePower;   
    float firstPathAmp1; 
} UWB_Diagnostics;


//----------------------------------------------
// ----------- Fonction publiques --------------
//----------------------------------------------
void polynomial_filter(float* d); //Filtre polynomial basé sur l'interpolation empirique
bool NLOS_filter (UWB_Diagnostics diag); //Filtre basée sur les puissances d'émission
bool innovationGate_filter(float current_d, float prev_d, float max_speed, float dt); //Filtre basée sur la vitesse max 
