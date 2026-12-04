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
static Corrector C;
static bool active = false;
static uint32_t t_prev = 0;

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

bool follower_begin(float d, float a0n, float a0e) {
  V2 v2, v1;
  float yaw1;
  if (!read_inputs(&v2, &v1, &yaw1)) return false;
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

  // Distance UWB : valide seulement si présente, positive et récente
float m21 = -1.0f;
float dist;
if (drones_get_dist(LEADER_ID, &dist) &&
    drones_dist_age_ms(LEADER_ID) <= UWB_MAX_AGE_MS &&
    isfinite(dist) && dist > 0.05f) {
  m21 = dist;

  // dt réellement écoulé
  uint32_t now = millis();
  float dt = (now - t_prev) * 0.001f;
  t_prev = now;
  if (dt < DT_MIN) dt = DT_MIN;
  if (dt > DT_MAX) dt = DT_MAX;

  *out = C.step(dt, v2, v1, yaw1, m21);
  return true;
}

void follower_stop() { active = false; }
bool follower_active() { return active; }
bool follower_set_param(const char *name, float value) { return C.setParam(name, value); }
