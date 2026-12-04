// Correcteur de formation (2 drones) : port C++ de swarm_pos.py
// Portable : aucune dépendance Arduino, compilable sur PC pour comparer avec Python.
#pragma once
#include <math.h>
#include <string.h>
#include <stdint.h>

constexpr float PI_F = 3.14159265358979f;

struct V2 {                      // petites fonctions : on les laisse dans le .h
  float x, y;
  V2(float x_ = 0, float y_ = 0) : x(x_), y(y_) {}
  V2 operator+(const V2& o) const { return V2(x + o.x, y + o.y); }
  V2 operator-(const V2& o) const { return V2(x - o.x, y - o.y); }
  V2 operator*(float k) const { return V2(x * k, y * k); }
  float norm() const { return sqrtf(x * x + y * y); }
};


float wrapPi(float a);           // déclaration seule

struct Params {
  float cp = 0.5f;          // raideur sur l'erreur de position
  float cd = 0.4f;          // amortissement
  float l_obs = 0.3f;       // gain de l'observateur (correction de la longueur)
  float tau = 0.2f;         // compensation de retard (s)
  float deadzone = 0.2f;    // zone morte sur la norme de l'erreur (m)
  float max_speed = 3.5f;   // m/s
  float max_acc = 2.5f;     // m/s^2
  float d_min = 2.0f;       // distance de sécurité (m)
  float yaw_rate = 0.5236f; // rad/s (30 deg/s)
};

struct Output {
  V2 u;            // vitesse commandée (nord, est), m/s
  float yaw_cmd;   // cap commandé (rad)
  V2 a;            // position relative estimée p2 - p1 (nord, est), m
  uint8_t flags;   // bit0 : saturation vitesse, bit1 : D_MIN actif, bit2 : UWB invalide
    float vd = 0.0f;     // vitesse verticale (NED : positive vers le bas), remplie par follower
};

class Corrector {
 public:
  Params p;
  bool setParam(const char* name, float v);
  void begin(float d, V2 a0, V2 v2, V2 v1, float yaw1);
  Output step(float dt, V2 v2, V2 v1, float yaw1, float m21);
 private:
  float d_ = 5.0f;
  V2 a_, v_lead_, u_prev_;
  float yaw_cmd_ = 0.0f;
};