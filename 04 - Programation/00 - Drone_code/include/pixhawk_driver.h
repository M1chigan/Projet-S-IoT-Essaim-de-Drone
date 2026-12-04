#pragma once
#include <stdint.h>
#include <cstddef>

//----------------------------------------------
// --------------- Variables -------------------
//----------------------------------------------
//Structure des datas pour faciliter la gestion d'information (Equivalent Objet java)
struct __attribute__((packed)) Attitude { float roll = 0, pitch = 0, yaw = 0; };                //[12 octects]
struct __attribute__((packed)) GPS      { int32_t lat_e7 = 0, lon_e7 = 0, alt_mm = 0;
                                          uint8_t fix_type = 0, satellites = 0; };              //[14 octects]
struct __attribute__((packed)) Altitude { float amsl_m = 0; };                                  //[4 octects]
struct __attribute__((packed)) Speed    { float vx = 0, vy = 0, vz = 0; };                      //[12 octects]


// ---------------------------------------------
// ----------- Fonction publiques --------------
//----------------------------------------------
bool initMAVLINK(); //Initialise la communication série avec le pixhawk
void pixhawk_update();  // Fonction principale a appeler elle permet de récupérer la TELEM du drone 

bool pixhawk_connected(); //Connaitre si on est connecté aux pixhawk
bool pixhawk_armed(); // Connaitre état de l'armement
uint32_t pixhawk_mode(); // Connaitre mode actif
bool pixhawk_get_attitude(Attitude* a);   //Obtenir attitude du Drone (true si nouvelle donnee)
bool pixhawk_get_gps(GPS* gps); //Obtenir GPS du Drone (true si nouvelle donnee)
bool pixhawk_get_speed(Speed* speed);
bool pixhawk_get_altitude(Altitude* alt); //Obtenir Altitude du Drone (true si nouvelle donnee)
bool pixhawk_get_ack(uint16_t* command, uint8_t* result);  //Connaître l'ACK d'un ordre
bool pixhawk_get_status_text(char* buffer, size_t max_len, uint8_t* severity); //Connaitre ce qu'il se passe sur le drone 


void move_body(float avant = 0, float droite = 0, float bas = 0); //Permet de bouger dans le repère du drone (Devant de 10, en bas de 20 etc)
void move_ned(float nord = 0, float est = 0, float bas = 0); //Permet de bouger dans le repère géographique (nord de 10, est de -20)
void set_velocity_body(float vx = 0, float vy = 0, float vz = 0);  //Permet de fixer la vitesse dans les axes
void set_yaw(float deg, bool relatif = true, bool horaire = true); //Permet d'établir de faire les rotations 
void set_velocity_ned(float vn, float ve, float vd, float yaw);
void sim_report(const char* name, float value); //Obetnir les donnés de la simulation (Attitude, GPS, Altitude)

void pixhawk_arm(bool on); //Permet d'armer le drone
void pixhawk_set_mode(uint8_t custom_mode);//Permet de fixer le mode du drone
void pixhawk_takeoff(float alt_m);//Permet de faire décoller le drone à une altitude 'alt_m'