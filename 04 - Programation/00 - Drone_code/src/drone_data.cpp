#include <Arduino.h>
#include "config.h"
#include "drone_data.h"


static D1 drone1;
static D2 drone2;
static D3 drone3;

#define FILL_DRONE(dst, p)                 \
    do {                                   \
        (dst).gps      = (p).gps;          \
        (dst).altitude = (p).z;            \
        (dst).z        = (p).z;            \
        (dst).speed    = (p).speed;        \
        (dst).attitude = (p).a;            \
        (dst).d[0]     = (p).d1;           \
        (dst).d[1]     = (p).d2;           \
        (dst).d[2]     = (p).d3;           \
        (dst).t_ms     = (p).t_ms;         \
        (dst).last_ms  = millis();         \
        (dst).valid    = true;             \
        (dst).last_ms  = millis();         \
        (dst).speed_ms = millis();         \
        (dst).valid    = true;             \
    } while (0)

// Accesseur en lecture : nullptr si id invalide ou drone sans données
static const D1 *get_valid_drone(uint8_t id) {
    const D1 *d = nullptr;
    switch (id) {
        case 1: d = &drone1; break;
        case 2: d = &drone2; break;
        case 3: d = &drone3; break;
        default: return nullptr;
    }
    return d->valid ? d : nullptr;
}

// Accesseur en écriture : ne vérifie pas valid (nécessaire pour la 1re mesure)
static D1 *get_drone_mut(uint8_t id) {
    switch (id) {
        case 1: return &drone1;
        case 2: return &drone2;
        case 3: return &drone3;
        default: return nullptr;
    }
}

void drones_data_population(Pkt p) {
    if (p.type != PKT_TELEM) return;
    switch (p.id) {
        case 1: FILL_DRONE(drone1, p); break;
        case 2: FILL_DRONE(drone2, p); break;
        case 3: FILL_DRONE(drone3, p); break;
        default: break;
    }
}

// ---------------------------------------------
// ------------------ Setter  -------------------
//----------------------------------------------

// id : drone avec qui on a mesuré la distance (1..DRONE_COUNT)
// Stocke la distance dans le drone local (DRONE_ID) : d[id-1]
bool drone_set_uwb(uint8_t id, float dist) {
    if (id < 1 || id > DRONE_COUNT || id == DRONE_ID) return false;
    if (!isfinite(dist) || dist < 0.0f) return false;

    D1 *me = get_drone_mut(DRONE_ID);
    if (!me) return false;

    me->d[id - 1] = dist;
    me->last_ms   = millis();
    me->valid     = true;
    me->d_ms[id - 1] = millis();
    return true;
}

bool drone_set_GPS(const GPS &gps) {
    D1 *me = get_drone_mut(DRONE_ID);
    if (!me) return false;

    me->gps     = gps;
    me->last_ms = millis();
    me->valid   = true;
    return true;
}

bool drone_set_attitude(const Attitude &att) {
    if (!isfinite(att.roll) || !isfinite(att.pitch) || !isfinite(att.yaw)) return false;

    D1 *me = get_drone_mut(DRONE_ID);
    if (!me) return false;

    me->attitude = att;
    me->last_ms  = millis();
    me->valid    = true;
    return true;
}

bool drone_set_altitude(const Altitude &alt) {
    if (!isfinite(alt.amsl_m)) return false;

    D1 *me = get_drone_mut(DRONE_ID);
    if (!me) return false;

    me->altitude = alt;
    me->z        = alt;      // comme FILL_DRONE : altitude et z reçoivent la même valeur
    me->last_ms  = millis();
    me->valid    = true;
    return true;
}

bool drone_set_speed(const Speed &speed) {
    if (!isfinite(speed.vx) || !isfinite(speed.vy) || !isfinite(speed.vz)) return false;

    D1 *me = get_drone_mut(DRONE_ID);
    if (!me) return false;

    me->speed   = speed;
    me->last_ms = millis();
    me->valid   = true;
    me->speed_ms = millis();
    return true;
}


// ---------------------------------------------
// ------------------ Getter -------------------
//----------------------------------------------

bool drones_get_altitude(uint8_t id, Altitude *alt) {
    const D1 *d = get_valid_drone(id);
    if (!d || !alt) return false;
    *alt = d->altitude;
    return true;
}

bool drones_get_GPS(uint8_t id, GPS *gps) {
    const D1 *d = get_valid_drone(id);
    if (!d || !gps) return false;
    *gps = d->gps;
    return true;
}

bool drones_get_speed(uint8_t id, Speed *speed) {
    const D1 *d = get_valid_drone(id);
    if (!d || !speed) return false;
    *speed = d->speed;
    return true;
}

bool drones_get_attitude(uint8_t id, Attitude *att) {
    const D1 *d = get_valid_drone(id);
    if (!d || !att) return false;
    *att = d->attitude;
    return true;
}

// Lecture de la distance mesurée vers le drone id
bool drones_get_dist(uint8_t id, float *dist) {
    if (id < 1 || id > DRONE_COUNT || !dist) return false;
    const D1 *me = get_valid_drone(DRONE_ID);
    if (!me) return false;
    *dist = me->d[id - 1];
    return true;
}

bool drones_get_uwb(float d[3]) {
    if (!d) return false;
    const D1 *me = get_valid_drone(DRONE_ID);
    if (!me) return false;
    d[0] = me->d[0];
    d[1] = me->d[1];
    d[2] = me->d[2];
    return true;
}

uint32_t drones_age_ms(uint8_t id) {
    const D1 *d = get_valid_drone(id);
    if (!d) return UINT32_MAX;
    return millis() - d->last_ms;
}

uint32_t drones_speed_age_ms(uint8_t id) {
    const D1 *d = get_valid_drone(id);
    if (!d || d->speed_ms == 0) return UINT32_MAX;
    return millis() - d->speed_ms;
}

uint32_t drones_dist_age_ms(uint8_t id) {
    if (id < 1 || id > DRONE_COUNT) return UINT32_MAX;
    const D1 *me = get_valid_drone(DRONE_ID);
    if (!me || me->d_ms[id - 1] == 0) return UINT32_MAX;
    return millis() - me->d_ms[id - 1];
}

