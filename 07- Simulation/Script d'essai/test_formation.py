from pymavlink import mavutil
import threading, time, math
import random
import numpy as np      
import csv
mav = mavutil.mavlink
DRONES = [2, 3]
REF = 1                                   # drone 1 (ESP32) : écouté, jamais commandé
CONN = 'udpin:127.0.0.1:14553'            # MAVProxy : output add 127.0.0.1:14553

m = mavutil.mavlink_connection(CONN)
send_lock = threading.Lock()
armed, mode, pos = {}, {}, {}
vel, last = {}, {}
yaw_now = {}
anchor = None

# ---------- Threads de fond : heartbeat + lecture ----------
def hb():
    while True:
        with send_lock:
            try: m.mav.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            except Exception: pass
        time.sleep(1)

def reader():
    while True:
        msg = m.recv_match(blocking=True, timeout=0.5)
        if msg is None:
            continue
        s, t = msg.get_srcSystem(), msg.get_type()
        if s not in DRONES + [REF]:
            continue
        if t == 'HEARTBEAT':
            armed[s] = bool(msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
            mode[s] = msg.custom_mode
        elif t == 'GLOBAL_POSITION_INT':
            pos[s] = (msg.lat / 1e7, msg.lon / 1e7, msg.relative_alt / 1000)
            vel[s] = (msg.vx / 100, msg.vy / 100)      # cm/s -> m/s (nord, est)
            last[s] = time.time()
        elif t == 'ATTITUDE':
            yaw_now[s] = msg.yaw
            #cmd(s, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 30, 250000)

threading.Thread(target=hb, daemon=True).start()
threading.Thread(target=reader, daemon=True).start()

# ---------- Envoi d'ordres ----------
def cmd(s, c, *p):
    p = list(p) + [0] * (7 - len(p))
    with send_lock:
        m.mav.command_long_send(s, 1, c, 0, *p)

def set_mode(s, md):
    with send_lock:
        m.mav.set_mode_send(s, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, md)

def goto(s, lat, lon, alt):
    with send_lock:
        m.mav.set_position_target_global_int_send(
            0, s, 1, mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            0b110111111000, int(lat * 1e7), int(lon * 1e7), alt,
            0, 0, 0, 0, 0, 0, 0, 0)

def offset_to_latlon(lat0, lon0, dn, de):
    return (lat0 + dn / 111320,
            lon0 + de / (111320 * math.cos(math.radians(lat0))))

# ---------- Formations : décalages (nord, est) en mètres autour de l'ancre ----------
def formation(name, d):
    forms = {
        'line':   {2: (0, -d / 2), 3: (0,  d / 2)},     # alignés est-ouest
        'column': {2: (-d / 2, 0), 3: (d / 2, 0)},      # alignés nord-sud
        'v':      {2: (-d, -d),    3: (-d,  d)},        # en V derrière l'ancre
        'diag':   {2: (0, 0),      3: (d, d)},          # en diagonale
    }
    return forms.get(name)

def get_anchor():
    if REF in pos:
        return pos[REF][:2]
    if 2 in pos:
        return pos[2][:2]
    return None

# ---------- Actions de la console ----------
def do_takeoff(alt):
    for s in DRONES:
        cmd(s, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 33, 50000)   # position à 4 Hz
        set_mode(s, 4)                                          # GUIDED
    time.sleep(1)
    t0 = time.time()
    while time.time() - t0 < 40 and not all(armed.get(s) for s in DRONES):
        for s in DRONES:
            if not armed.get(s):
                cmd(s, mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        time.sleep(2)
    if not all(armed.get(s) for s in DRONES):
        print("Armement échoué :", armed, "(GPS prêt ? regarde les PreArm dans MAVProxy)")
        return
    for s in DRONES:
        cmd(s, mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt)
    print(f"Décollage à {alt} m envoyé.")

def do_form(name, d, alt):
    offs = formation(name, d)
    if offs is None:
        print("Formations :", ", ".join(['line', 'column', 'v', 'diag']))
        return
    a = get_anchor()
    if a is None:
        print("Aucune position reçue, pas d'ancre.")
        return
    for s in DRONES:
        lat, lon = offset_to_latlon(a[0], a[1], *offs[s])
        goto(s, lat, lon, alt)
    print(f"Formation '{name}' (espacement {d} m, alt {alt} m) envoyée.")

def do_place(s, dn, de, alt):
    a = get_anchor()
    if a is None or s not in DRONES:
        print("Ancre absente ou drone non commandable.")
        return
    lat, lon = offset_to_latlon(a[0], a[1], dn, de)
    goto(s, lat, lon, alt)
    print(f"Drone {s} -> N{dn:+} m, E{de:+} m, alt {alt} m")

def do_takeoff_one(s, alt):
    cmd(s, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 33, 100000)
    set_mode(s, 4)                                   # GUIDED
    time.sleep(1)
    t0 = time.time()
    while time.time() - t0 < 30 and not armed.get(s):
        cmd(s, mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        time.sleep(2)
    if not armed.get(s):
        print(f"Drone {s} : armement échoué (regarde les PreArm dans MAVProxy).")
        return
    cmd(s, mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt)
    print(f"Drone {s} : décollage à {alt} m envoyé.")

def do_goto(s, lat, lon, alt):
    if not armed.get(s):
        print(f"Drone {s} n'est pas armé : fais d'abord 'takeoff1 {s}'.")
        return
    set_mode(s, 4)                                   # GUIDED obligatoire
    goto(s, lat, lon, alt)
    print(f"Drone {s} -> lat={lat:.6f} lon={lon:.6f} alt={alt} m")


def do_status():
    for s in [REF] + DRONES:
        p = pos.get(s)
        txt = f"lat={p[0]:.6f} lon={p[1]:.6f} alt={p[2]:.1f} m" if p else "pas de position"
        print(f"  drone {s}: armé={armed.get(s)} mode={mode.get(s)} {txt}")
    if 2 in pos and 3 in pos:
        dn = (pos[2][0] - pos[3][0]) * 111320
        de = (pos[2][1] - pos[3][1]) * 111320 * math.cos(math.radians(pos[2][0]))
        print(f"  distance 2-3 : {math.hypot(dn, de):.1f} m")

# ---------- Asservissement de formation (port du code MATLAB) ----------
CP, CD = 0.6, 0.4          # ressort, amortisseur
L_OBS = 0.3                # gain observateur (petit = plus lisse)
UWB_STD = 0.05             # bruit UWB simulé (m)
MAX_SPEED = 2.5            # saturation (m/s)
MAX_ACC = 2.5              # accélération max (m/s²)
TAU = 0.2                  # compensation de retard (s)
DEADZONE = 0.1             # zone morte sur l'erreur de distance (m)
W23 = {2: 1.0, 3: 1.0}     # poids du lien 2-3 : le 2 suit surtout le leader
DT = 0.05
NEIGH = {2: [1, 3], 3: [1, 2]}
follow_stop = threading.Event()
follow_thread = None

def send_vel(s, vn, ve, vd, yaw=0.0):
    with send_lock:
        m.mav.set_position_target_local_ned_send(
            0, s, 1, mav.MAV_FRAME_LOCAL_NED,
            0b100111000111,            # vitesse + yaw (yaw_rate ignoré)
            0, 0, 0, vn, ve, vd, 0, 0, 0, yaw, 0)

def dead(err, z):
    if abs(err) < z: return 0.0
    return err - z if err > 0 else err + z

def observer_step(a, b, v1, v2, v3, m21, m31, m23):
    """a = p2-p1, b = p3-p1 (nord, est). m* = distances mesurées."""
    # prédiction avec les vitesses relatives
    a = a + (v2 - v1) * DT
    b = b + (v3 - v1) * DT
    ea, eb = a.copy(), b.copy()
    na, nb = np.linalg.norm(a), np.linalg.norm(b)
    c = a - b
    nc = np.linalg.norm(c)
    # correction : une distance par côté du triangle
    if na > 0.01: ea += a / na * L_OBS * (m21 - na)
    if nb > 0.01: eb += b / nb * L_OBS * (m31 - nb)
    if nc > 0.01:
        k = c / nc * L_OBS * (m23 - nc)
        ea += k
        eb -= k
    return ea, eb

def follow_loop(d, alt):
    ids = [REF] + DRONES
    lat0, lon0 = pos[REF][:2]
    kx = 111320 * math.cos(math.radians(lat0))

    def snapshot():
        ne = {s: np.array([(pos[s][0] - lat0) * 111320,
                           (pos[s][1] - lon0) * kx]) for s in ids}
        ve = {s: np.array(vel[s]) for s in ids}
        return ne, ve

    ne, ve = snapshot()
    yaw_fix = yaw_now.get(REF, 0.0)

    # Init SANS GPS : triangle équilatéral derrière le leader (2 à gauche, 3 à droite)
    h = d * math.sqrt(3) / 2
    a = np.array([-h, -d / 2])          # p2 - p1
    b = np.array([-h,  d / 2])          # p3 - p1

    v_lead = ve[REF].copy()
    u_prev = {i: ve[i].copy() for i in DRONES}
    t_next = time.time()
    it = 0
    t_start = time.time()
    logf = open('follow_log.csv', 'w', newline='')
    logw = csv.writer(logf)
    logw.writerow(['t', 'd21', 'd31', 'd23', 'e21', 'e31', 'e23',
                'obs_err2', 'obs_err3', 'dir2', 'v1', 'v2', 'v3', 'u2', 'u3'])
    uout = {}

    while not follow_stop.is_set():
        t_next += DT
        it += 1
        if any(time.time() - last.get(s, 0) > 1.0 for s in ids):
            for s in DRONES:
                send_vel(s, 0, 0, 0, yaw_fix)       # télémétrie perdue : freinage
            time.sleep(DT)
            continue

        ne, ve = snapshot()

        # --- UWB simulé : vraies distances (GPS) + bruit ---
        m21 = np.linalg.norm(ne[2] - ne[1]) + random.gauss(0, UWB_STD)
        m31 = np.linalg.norm(ne[3] - ne[1]) + random.gauss(0, UWB_STD)
        m23 = np.linalg.norm(ne[2] - ne[3]) + random.gauss(0, UWB_STD)

        # --- Observateur joint ---
        a, b = observer_step(a, b, ve[1], ve[2], ve[3], m21, m31, m23)

        # --- Compensation de retard (pour la commande seulement) ---
        a_c = a + (ve[2] - ve[1]) * TAU
        b_c = b + (ve[3] - ve[1]) * TAU
        c_c = a_c - b_c                              # p2 - p3

        # liens de chaque suiveur : (vecteur i-j estimé, voisin j, poids)
        links = {
            2: [(a_c,  1, 1.0), ( c_c, 3, W23[2])],
            3: [(b_c,  1, 1.0), (-c_c, 2, W23[3])],
        }

        v_lead = 0.6 * v_lead + 0.4 * ve[REF]        # vitesse du leader lissée

        for i in DRONES:
            F = np.zeros(2); Dm = np.zeros(2)
            for rel, j, w in links[i]:
                de = np.linalg.norm(rel)
                if de > 0.01:
                    err = dead(de - d, DEADZONE)
                    F  += rel / de * CP * err * w
                    Dm += (ve[i] - ve[j]) * CD * w
            u = v_lead - F - Dm

            nu = np.linalg.norm(u)                    # saturation vitesse
            if nu > MAX_SPEED:
                u = u / nu * MAX_SPEED
            dv = u - u_prev[i]                        # limite d'accélération
            ndv = np.linalg.norm(dv)
            if ndv > MAX_ACC * DT:
                u = u_prev[i] + dv / ndv * MAX_ACC * DT
            u_prev[i] = u

            vd = max(-1.0, min(1.0, 0.3 * (pos[i][2] - alt)))

            uout[i] = float(np.linalg.norm(u))
            send_vel(i, float(u[0]), float(u[1]), vd, yaw_fix)

        ta, tb = ne[2] - ne[1], ne[3] - ne[1]
        dir2 = math.degrees(math.atan2(a[1], a[0]) - math.atan2(ta[1], ta[0]))
        dir2 = (dir2 + 180) % 360 - 180
        logw.writerow([round(time.time() - t_start, 2),
                       np.linalg.norm(ta), np.linalg.norm(tb), np.linalg.norm(ta - tb),
                       np.linalg.norm(a), np.linalg.norm(b), np.linalg.norm(a - b),
                       np.linalg.norm(a - ta), np.linalg.norm(b - tb), dir2,
                       np.linalg.norm(ve[1]), np.linalg.norm(ve[2]), np.linalg.norm(ve[3]),
                       uout.get(2, 0), uout.get(3, 0)])

        time.sleep(max(0, t_next - time.time()))
    logf.close()
    for s in DRONES:
        send_vel(s, 0, 0, 0, yaw_fix)

leader_stop = threading.Event()

def goto_slow(s, lat, lon, alt, vmax):
    leader_stop.clear()
    yaw = yaw_now.get(s, 0.0)
    def run():
        while not leader_stop.is_set():
            if s not in pos:
                break
            lat0, lon0, h = pos[s]
            dn = (lat - lat0) * 111320
            de = (lon - lon0) * 111320 * math.cos(math.radians(lat0))
            dist = math.hypot(dn, de)
            if dist < 1.0:                        # arrivé (rayon 1 m)
                break
            k = min(vmax, 0.5 * dist) / dist      # ralentit à l'approche
            vd = max(-1.0, min(1.0, 0.3 * (h - alt)))
            send_vel(s, dn * k, de * k, vd, yaw)
            time.sleep(0.1)
        send_vel(s, 0, 0, 0, yaw)
        print(f"Drone {s} : arrivé ou arrêté.")
    set_mode(s, 4)
    threading.Thread(target=run, daemon=True).start()

def do_follow(d, alt):
    global follow_thread
    if follow_thread and follow_thread.is_alive():
        print("Déjà en cours : 'unfollow' d'abord."); return
    if not all(s in pos and s in vel for s in [REF] + DRONES):
        print("Il manque position/vitesse d'un drone."); return
    if not all(armed.get(s) for s in [REF] + DRONES):
        print("Les 3 drones doivent être armés et en vol."); return
    for s in DRONES: set_mode(s, 4)                 # GUIDED
    follow_stop.clear()
    follow_thread = threading.Thread(target=follow_loop, args=(d, alt), daemon=True)
    follow_thread.start()
    print(f"Suivi actif : triangle de {d} m, alt {alt} m.")

def do_unfollow():
    follow_stop.set()
    print("Suivi arrêté.")








HELP = """Commandes :
  status                         état des drones et distance 2-3
  takeoff [alt]                  GUIDED + armement + décollage (défaut 10 m)
  form <line|column|v|diag> [espacement=10] [alt=10]
  place <2|3> <nord> <est> [alt] position relative à l'ancre (m)
  takeoff1 <id> [alt]            arme et décolle un seul drone (ex. le 1)
  goto <id> <lat> <lon> [alt]    va à un point GPS (alt relative, défaut 10 m)
  follow [espacement=5] [alt=10]  suivi automatique du drone 1 (triangle)
  unfollow                        arrête le suivi
  rtl | land                     retour maison / atterrissage
  help | quit"""

print("Attente des drones...")
t0 = time.time()
while time.time() - t0 < 15 and not all(s in armed for s in DRONES):
    time.sleep(0.5)
print("Drones vus :", sorted(armed))
print(HELP)

while True:
    try:
        parts = input("swarm> ").split()
    except (EOFError, KeyboardInterrupt):
        break
    if not parts:
        continue
    c, a = parts[0], parts[1:]
    try:
        if c == 'status':   do_status()
        elif c == 'takeoff': do_takeoff(float(a[0]) if a else 10)
        elif c == 'form':
            do_form(a[0] if a else '', float(a[1]) if len(a) > 1 else 10,
                    float(a[2]) if len(a) > 2 else 10)
        elif c == 'place':  do_place(int(a[0]), float(a[1]), float(a[2]),
                                     float(a[3]) if len(a) > 3 else 10)
        elif c == 'rtl':
            for s in DRONES: set_mode(s, 6)
        elif c == 'land':
            for s in DRONES: set_mode(s, 9)

        elif c == 'takeoff1':
            do_takeoff_one(int(a[0]), float(a[1]) if len(a) > 1 else 10)

        elif c == 'goto':
            goto_slow(int(a[0]), float(a[1]), float(a[2]),
                      float(a[4]) if len(a) > 4 else 10,
                      float(a[3]) if len(a) > 3 else 0.6)
        elif c == 'stop':
            leader_stop.set()
        

        elif c == 'follow':   do_follow(float(a[0]) if a else 5,
                                        float(a[1]) if len(a) > 1 else 10)
        elif c == 'unfollow': do_unfollow()

        elif c in ('quit', 'exit'): break
        else: print(HELP)
    except (IndexError, ValueError):
        print("Arguments invalides.\n" + HELP)