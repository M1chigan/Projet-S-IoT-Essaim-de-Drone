#include <Arduino.h>
#include "config.h"
#include "drone_data.h"
#include "follower.h"
// ====== À VÉRIFIER selon ta structure (je ne vois pas drone_data.h) ======
static const float SPEED_TO_MS = 1.0f;   // vx, vy en m/s -> 1.0 ; en cm/s (MAVLink brut) -> 0.01f
static const float YAW_TO_RAD  = 1.0;   // yaw en radians -> 1.0 ; en degrés -> PI_F / 180.0f
// Hypothèses : Speed.vx = vitesse NORD, Speed.vy = vitesse EST (repère NED),
//              Attitude.yaw = cap par rapport au nord, positif vers l'est.
// ========================================================================

static const float    DT_MIN = 0.01f, DT_MAX = 0.2f;
static const uint32_t MAX_AGE_MS = 1000, UWB_MAX_AGE_MS = 500, UWB_LOST_MS = 3000;

// Régulation d'altitude : le suiveur garde la même hauteur que le leader (+ un décalage voulu)
static const float ALT_KP          = 0.4f;    // (m/s) par mètre d'erreur
static const float ALT_DEADZONE    = 0.3f;    // m : bruit du baromètre
static const float ALT_VMAX        = 1.0f;    // m/s
static const float ALT_ACC         = 1.0f;    // m/s^2
static const float ALT_FILT        = 0.2f;    // poids de la nouvelle mesure (filtre passe-bas)
static const float ALT_MAX_DESCENT = 3.0f;    // m : jamais plus bas que (hauteur de départ - 3 m)
static const float ALT_MAX_CLIMB   = 10.0f;   // m : jamais plus haut que (hauteur de départ + 10 m)

static Corrector C;
static bool active = false;
static uint32_t t_prev = 0;

// État de l'altitude
static bool  alt_ok = false;      // référence d'altitude disponible
static float dz_ref = 0.0f;       // (z_suiveur - z_leader) mesuré au départ = écart des baromètres (même hauteur au départ)
static float z_start = 0.0f;      // altitude AMSL du suiveur au départ
static float alt_offset = 0.0f;   // écart voulu suiveur - leader
static float e_f = 0.0f;          // erreur d'altitude filtrée
static float vd_prev = 0.0f;      // dernière vitesse verticale commandée

static bool read_inputs(V2 *v2, V2 *v1, float *yaw1) {
  Speed s2, s1;
  Attitude a1;
  if (!drones_get_speed(DRONE_ID, &s2)) return false;
  if (!drones_get_speed(LEADER_ID, &s1)) return false;
  if (!drones_get_attitude(LEADER_ID, &a1)) return false;
  if (!isfinite(s2.vx) || !isfinite(s2.vy) || !isfinite(s1.vx) || !isfinite(s1.vy) ||
      !isfinite(a1.yaw)) return false;
  *v2 = V2(s2.vx * SPEED_TO_MS, s2.vy * SPEED_TO_MS);
  *v1 = V2(s1.vx * SPEED_TO_MS, s1.vy * SPEED_TO_MS);
  *yaw1 = a1.yaw * YAW_TO_RAD;
  return true;
}

static bool read_altitudes(float *z2, float *z1) {
  Altitude a2, a1;
  if (!drones_get_altitude(DRONE_ID, &a2)) return false;
  if (!drones_get_altitude(LEADER_ID, &a1)) return false;
  if (!isfinite(a2.amsl_m) || !isfinite(a1.amsl_m)) return false;
  *z2 = a2.amsl_m;
  *z1 = a1.amsl_m;
  return true;
}

bool follower_begin(float d, float a0n, float a0e) {
  if (DRONE_ID == LEADER_ID) return false;          // le leader ne suit personne
  V2 v2, v1;
  float yaw1;
  if (!read_inputs(&v2, &v1, &yaw1)) return false;
 
  // Référence d'altitude : on suppose les deux drones à la même hauteur au départ
  float z2, z1;
  alt_ok = read_altitudes(&z2, &z1);
  if (alt_ok) {
    dz_ref = z2 - z1;
    z_start = z2;
  }
  e_f = 0.0f;
  vd_prev = 0.0f;
 
  C.begin(d, V2(a0n, a0e), v2, v1, yaw1);
  t_prev = millis();
  active = true;
  return true;
}

bool follower_begin(float d) {
  V2 v2, v1;
  float yaw1;
  if (!read_inputs(&v2, &v1, &yaw1)) return false;
  // derrière le leader, dans l'axe de son cap
  return follower_begin(d, -cosf(yaw1) * d, -sinf(yaw1) * d);
}

bool follower_update(Output *out) {
  if (!active || !out) return false;
  if (drones_speed_age_ms(DRONE_ID) > MAX_AGE_MS) return false;
  if (drones_age_ms(LEADER_ID) > MAX_AGE_MS) return false;

  V2 v2, v1;
  float yaw1;
  if (!read_inputs(&v2, &v1, &yaw1)) return false;

    // Différence d'altitude PHYSIQUE suiveur - leader (écart des baromètres retiré)
  float z2 = 0.0f, z1 = 0.0f, dz_phys = 0.0f;
  bool have_alt = alt_ok && read_altitudes(&z2, &z1);
  if (have_alt) dz_phys = (z2 - z1) - dz_ref; 

  // Distance UWB : valide seulement si présente, positive et récente (utilisée telle quelle, en 3D)
  if (drones_dist_age_ms(LEADER_ID) > UWB_LOST_MS) return false;
  float m21 = -1.0f;
  float dist = 0.0f;
  if (drones_dist_age_ms(LEADER_ID) <= UWB_MAX_AGE_MS &&
      drones_get_dist(LEADER_ID, &dist) && isfinite(dist) && dist > 0.05f) {
    m21 = dist;
  }

  // dt réellement écoulé
  uint32_t now = millis();
  float dt = (now - t_prev) * 0.001f;
  t_prev = now;
  if (dt < DT_MIN) dt = DT_MIN;
  if (dt > DT_MAX) dt = DT_MAX;

  *out = C.step(dt, v2, v1, yaw1, m21);

  // Vitesse verticale (NED : positive vers le bas)
  float vd = 0.0f;
  if (have_alt) {
    float e = dz_phys - alt_offset;                       // > 0 : le suiveur est trop haut
    e_f += ALT_FILT * (e - e_f);
    float ee = 0.0f;
    if (e_f > ALT_DEADZONE) ee = e_f - ALT_DEADZONE;
    else if (e_f < -ALT_DEADZONE) ee = e_f + ALT_DEADZONE;
    float vcmd = ALT_KP * ee;
    if (vcmd > ALT_VMAX) vcmd = ALT_VMAX;
    if (vcmd < -ALT_VMAX) vcmd = -ALT_VMAX;
 
    float z_rel = z2 - z_start;                           // hauteur par rapport au départ
    if (vcmd > 0.0f && z_rel < -ALT_MAX_DESCENT) vcmd = 0.0f;   // plancher : on ne descend plus
    if (vcmd < 0.0f && z_rel >  ALT_MAX_CLIMB)   vcmd = 0.0f;   // plafond : on ne monte plus
 
    float dv = vcmd - vd_prev;                            // limite d'accélération verticale
    float lim = ALT_ACC * dt;
    if (dv > lim) dv = lim;
    if (dv < -lim) dv = -lim;
    vd_prev += dv;
    vd = vd_prev;
  } else {
    vd_prev = 0.0f;                                       // pas d'altitude fiable : on garde la hauteur
  }
  out->vd = vd;
  return true;
  return true;
}

void follower_stop() { active = false; }
bool follower_active() { return active; }
bool follower_set_param(const char *name, float value) { return C.setParam(name, value); }
void follower_set_alt_offset(float meters) { alt_offset = meters; }