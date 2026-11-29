#pragma once

#include <stdint.h>


//----------------------------------------------
// --------------- Variables -------------------
//----------------------------------------------
//Structure des datas pour faciliter la gestion d'information (Equivalent Objet java)
struct __attribute__((packed)) Attitude { float roll = 0, pitch = 0, yaw = 0; };                //[12 octects]
struct __attribute__((packed)) GPS      { int32_t lat_e7 = 0, lon_e7 = 0, alt_mm = 0;
                                          uint8_t fix_type = 0, satellites = 0; };              //[14 octects]
struct __attribute__((packed)) Altitude { float amsl_m = 0; };                                  //[4 octects]
struct __attribute__((packed)) Speed    { float vx = 0, vy = 0, vz = 0; };

// ---------------------------------------------
// ----------- Fonction publiques --------------
//----------------------------------------------

bool initMAVLINK();
void pixhawk_update();
bool pixhawk_connected();
bool pixhawk_get_attitude (Attitude* a);
bool pixhawk_get_gps(GPS* gps);
bool pixhawk_get_altitude(Altitude* alt);




