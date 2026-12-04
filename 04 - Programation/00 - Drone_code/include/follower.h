// Couche entre drone_data (magasin de données) et le correcteur.
#pragma once
#include <stdint.h>
#include "correcteur.h"

// Démarre le suivi à d mètres derrière le leader.
// Version 1 : position relative de départ supposée "derrière le leader, dans l'axe de son cap".
bool follower_begin(float d);
// Version 2 : position relative de départ fournie (nord, est, en m, du leader vers le suiveur).
bool follower_begin(float d, float a0_north, float a0_east);

// À appeler à cadence régulière (10-20 Hz). Renvoie false si les données sont absentes
// ou périmées : l'appelant doit alors freiner le suiveur (vitesse nulle).
bool follower_update(Output *out);

void follower_stop();
bool follower_active();
bool follower_set_param(const char *name, float value);
void follower_set_alt_offset(float meters);     // <- la ligne ajoutée