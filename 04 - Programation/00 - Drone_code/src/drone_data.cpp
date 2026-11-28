#include <Arduino.h>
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
    } while (0)


// Retourne un pointeur vers l'état du drone, ou nullptr si l'id est invalide / données absentes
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

void drones_data_population(Pkt p) {
    if (p.type != PKT_TELEM) return;   // à décommenter si PKT_TELEM est défini
    switch (p.id) {
        case 1: FILL_DRONE(drone1, p); break;
        case 2: FILL_DRONE(drone2, p); break;
        case 3: FILL_DRONE(drone3, p); break;
        default: break; // id inconnu : on ignore
    }
}

void refresh_state_drone() {
    uint32_t now = millis();
    if (drone1.valid && (now - drone1.last_ms) > DRONE_TIMEOUT_MS) drone1.valid = false;
    if (drone2.valid && (now - drone2.last_ms) > DRONE_TIMEOUT_MS) drone2.valid = false;
    if (drone3.valid && (now - drone3.last_ms) > DRONE_TIMEOUT_MS) drone3.valid = false;
}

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

bool drones_get_speed(uint8_t id, Speed *speed) {
    const D1 *d = get_valid_drone(id);
    if (!d || !speed) return false;
    *speed = d->speed;
    return true;
}