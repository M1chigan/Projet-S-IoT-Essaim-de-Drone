#pragma once
#include <stdint.h>
#include "pixhawk_driver.h" 



//----------------------------------------------
// ----------- Fonction publiques --------------
//----------------------------------------------
void multitache_start();

void follow_request(int r, float d);