// ---------------------------------------------
// ---------------- Desciption -----------------
//----------------------------------------------

#include "correcteur.h"

float wrapPi(float a) {
  while (a > PI_F) a -= 2 * PI_F;
  while (a < -PI_F) a += 2 * PI_F;
  return a;
}

bool Corrector::setParam(const char* name, float v) {
  if (!strcmp(name, "cp")) p.cp = v;
    else if (!strcmp(name, "cd")) p.cd = v;
    else if (!strcmp(name, "l_obs")) p.l_obs = v;
    else if (!strcmp(name, "tau")) p.tau = v;
    else if (!strcmp(name, "deadzone")) p.deadzone = v;
    else if (!strcmp(name, "max_speed")) p.max_speed = v;
    else if (!strcmp(name, "max_acc")) p.max_acc = v;
    else if (!strcmp(name, "d_min")) p.d_min = v;
    else if (!strcmp(name, "yaw_rate")) p.yaw_rate = v;
    else return false;
    return true;
}

void Corrector::begin(float d, V2 a0, V2 v2, V2 v1, float yaw1) {
  d_ = d; a_ = a0; v_lead_ = v1; u_prev_ = v2; yaw_cmd_ = yaw1;
}

Output Corrector::step(float dt, V2 v2, V2 v1, float yaw1, float m21) {
  uint8_t flags = 0;

    // Cap du suiveur = cap du leader, avec limite de rotation
    float st = p.yaw_rate * dt;
    float dy = wrapPi(yaw1 - yaw_cmd_);
    if (dy > st) dy = st;
    if (dy < -st) dy = -st;
    yaw_cmd_ = wrapPi(yaw_cmd_ + dy);

    // Place visée : d mètres derrière le leader, dans l'axe de son cap
    V2 back(-cosf(yaw_cmd_), -sinf(yaw_cmd_));
    V2 a_des = back * d_;

    // Observateur : prédiction par les vitesses, correction de la longueur par l'UWB
    V2 vrel = v2 - v1;
    a_ = a_ + vrel * dt;
    float na = a_.norm();
    if (m21 >= 0) {
      if (na > 0.01f) a_ = a_ + a_ * (1.0f / na) * (p.l_obs * (m21 - na));
    } else {
      flags |= 4;
    }

    V2 a_c = a_ + vrel * p.tau;            // compensation de retard
    v_lead_ = v_lead_ * 0.6f + v1 * 0.4f;  // vitesse du leader lissée

    // Erreur de position avec zone morte sur la norme
    V2 err = a_c - a_des;
    float ne = err.norm();
    if (ne < p.deadzone) err = V2(0, 0);
    else err = err * ((ne - p.deadzone) / ne);

    V2 u = v_lead_ - err * p.cp - vrel * p.cd;

    // Sécurité : trop près du leader
    float nr = a_c.norm();
    if (nr > 0.01f && nr < p.d_min) {
      u = u + a_c * (1.0f / nr) * (p.d_min - nr);
      flags |= 2;
    }

    // Saturation de vitesse
    float nu = u.norm();
    if (nu > p.max_speed) {
      u = u * (p.max_speed / nu);
      flags |= 1;
    }
    // Limite d'accélération
    V2 dv = u - u_prev_;
    float ndv = dv.norm();
    float lim = p.max_acc * dt;
    if (ndv > lim) u = u_prev_ + dv * (lim / ndv);
    u_prev_ = u;

    Output o;
    o.u = u;
    o.yaw_cmd = yaw_cmd_;
    o.a = a_;
    o.flags = flags;
    return o;
  }