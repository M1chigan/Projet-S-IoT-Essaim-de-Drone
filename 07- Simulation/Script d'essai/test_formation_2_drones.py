from pymavlink import mavutil
import threading, time, math
import random
import numpy as np
import csv

mav = mavutil.mavlink
DRONES = [2]
REF = 1                                   # drone 1 (leader)
CONN = 'udpin:127.0.0.1:14553'            # MAVProxy : output add 127.0.0.1:14553

m = mavutil.mavlink_connection(CONN)
send_lock = threading.Lock()
armed, mode, pos = {}, {}, {}
vel, last = {}, {}
yaw_now, yaw_t = {}, {}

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
            yaw_t[s] = time.time()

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

def request_streams(ids):
    """Position/vitesse à 10 Hz, attitude à 10 Hz."""
    for s in ids:
        cmd(s, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 33, 100000)
        cmd(s, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 30, 100000)

# ---------- Formations : décalages (nord, est) en mètres autour de l'ancre ----------
def formation(name, d):
    forms = {
        'line':   {2: (0, -d / 2), 3: (0,  d / 2)},
        'column': {2: (-d / 2, 0), 3: (d / 2, 0)},
        'v':      {2: (-d, -d),    3: (-d,  d)},
        'diag':   {2: (0, 0),      3: (d, d)},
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
    request_streams(DRONES)
    for s in DRONES:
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
    request_streams([s])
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

def do_status():
    for s in [REF] + DRONES:
        p = pos.get(s)
        txt = f"lat={p[0]:.6f} lon={p[1]:.6f} alt={p[2]:.1f} m" if p else "pas de position"
        yw = f"yaw={math.degrees(yaw_now[s]):.0f}°" if s in yaw_now else "yaw=?"
        print(f"  drone {s}: armé={armed.get(s)} mode={mode.get(s)} {yw} {txt}")
    if REF in pos and 2 in pos:
        dn = (pos[2][0] - pos[REF][0]) * 111320
        de = (pos[2][1] - pos[REF][1]) * 111320 * math.cos(math.radians(pos[2][0]))
        print(f"  distance 1-2 : {math.hypot(dn, de):.1f} m")

# ---------- Asservissement de formation (POSITION derrière le leader, 2 drones) ----------
CP, CD = 0.5, 0.4          # raideur et amortissement sur l'erreur de position
L_OBS = 0.3                # gain observateur (correction de la longueur par l'UWB)
K_DIR = 0.0                # recalage de direction : DOIT rester à 0 ici (sinon l'erreur latérale devient invisible)
UWB_STD = 0.15            # bruit UWB simulé (m)
MAX_SPEED = 3.5            # saturation (m/s), au-dessus de la vitesse du leader
MAX_ACC = 2.5              # accélération max (m/s²)
TAU = 0.2                  # compensation de retard (s)
DEADZONE = 0.1             # zone morte sur l'erreur de position (m, sur la norme)
D_MIN = 2.0                # distance de sécurité : repousse si le suiveur est plus près
YAW_RATE = math.radians(30)  # rotation max du cap commandé (rad/s)
YAW_TIMEOUT = 1.0          # cap leader périmé au-delà de (s) : on freine
DT = 0.05
follow_stop = threading.Event()
follow_thread = None
leader_stop = threading.Event()

def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi

def send_vel(s, vn, ve, vd, yaw=None):
    """Commande en vitesse NED. yaw=None : le cap est laissé à l'autopilote."""
    mask = 0b110111000111 if yaw is None else 0b100111000111
    with send_lock:
        m.mav.set_position_target_local_ned_send(
            0, s, 1, mav.MAV_FRAME_LOCAL_NED, mask,
            0, 0, 0, vn, ve, vd, 0, 0, 0, 0.0 if yaw is None else yaw, 0)

def dead_vec(err, z):
    """Zone morte sur la norme d'un vecteur."""
    n = np.linalg.norm(err)
    return np.zeros(2) if n < z else err * (n - z) / n

def observer_step(a, v1, v2, m21, back):
    """a = p2 - p1 (nord, est). Prédiction par les vitesses, correction de la longueur par l'UWB."""
    a = a + (v2 - v1) * DT
    na = np.linalg.norm(a)
    if na > 0.01:
        a = a + a / na * L_OBS * (m21 - na)
    na = np.linalg.norm(a)
    if K_DIR > 0 and na > 0.01:
        a = (1 - K_DIR) * a + K_DIR * na * back
        a = a / np.linalg.norm(a) * na
    return a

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
    yaw_cmd = yaw_now.get(REF, 0.0)                 # cap envoyé au suiveur
    back = np.array([-math.cos(yaw_cmd), -math.sin(yaw_cmd)])

    # Init UNIQUE à partir du GPS : position relative de départ (le seul usage du GPS dans l'estimation)
    a = ne[2] - ne[1]

    v_lead = ve[REF].copy()
    u_prev = {i: ve[i].copy() for i in DRONES}
    t_next = time.time()
    t_start = time.time()
    logf = open('follow_log.csv', 'w', newline='')
    logw = csv.writer(logf)
    logw.writerow(['t', 'd21', 'e21', 'obs_err2', 'dir2', 'v1', 'v2', 'u2', 'yaw_err',
                   'place_err', 'lat_err', 'brg_err'])
    uout = {}

    while not follow_stop.is_set():
        t_next += DT
        stale = any(time.time() - last.get(s, 0) > 1.0 for s in ids)
        stale_yaw = time.time() - yaw_t.get(REF, 0) > YAW_TIMEOUT
        if stale or stale_yaw:
            for s in DRONES:
                send_vel(s, 0, 0, 0, yaw_cmd)       # donnée périmée : freinage
            time.sleep(DT)
            continue

        ne, ve = snapshot()

        # --- Cap du suiveur = cap du leader, avec limite de rotation ---
        psi = yaw_now[REF]
        step = YAW_RATE * DT
        yaw_cmd = wrap(yaw_cmd + max(-step, min(step, wrap(psi - yaw_cmd))))
        back = np.array([-math.cos(yaw_cmd), -math.sin(yaw_cmd)])   # derrière le leader
        a_des = d * back                                            # place visée / leader

        # --- UWB simulé + observateur ---
        m21 = np.linalg.norm(ne[2] - ne[1]) + random.gauss(0, UWB_STD)
        a = observer_step(a, ve[1], ve[2], m21, back)

        a_c = a + (ve[2] - ve[1]) * TAU             # compensation de retard
        v_lead = 0.6 * v_lead + 0.4 * ve[REF]       # vitesse du leader lissée

        for i in DRONES:
            err = dead_vec(a_c - a_des, DEADZONE)   # erreur de POSITION (vecteur nord/est)
            F = CP * err
            Dm = CD * (ve[i] - ve[REF])
            u = v_lead - F - Dm

            nr = np.linalg.norm(a_c)                # sécurité : trop près du leader
            if 0.01 < nr < D_MIN:
                u = u + a_c / nr * (D_MIN - nr) * 1.0

            nu = np.linalg.norm(u)                  # saturation vitesse
            if nu > MAX_SPEED:
                u = u / nu * MAX_SPEED
            dv = u - u_prev[i]                      # limite d'accélération
            ndv = np.linalg.norm(dv)
            if ndv > MAX_ACC * DT:
                u = u_prev[i] + dv / ndv * MAX_ACC * DT
            u_prev[i] = u

            vd = max(-1.0, min(1.0, 0.3 * (pos[i][2] - alt)))
            uout[i] = float(np.linalg.norm(u))
            send_vel(i, float(u[0]), float(u[1]), vd, yaw_cmd)

        # --- Log ---
        ta = ne[2] - ne[1]                          # vraie position relative (GPS, debug seulement)
        dir2 = math.degrees(math.atan2(a[1], a[0]) - math.atan2(ta[1], ta[0]))
        dir2 = (dir2 + 180) % 360 - 180
        yaw_err = (math.degrees(wrap(yaw_now[2] - yaw_now[REF]))
                   if 2 in yaw_now and REF in yaw_now else float('nan'))
        perp = np.array([-back[1], back[0]])
        place_err = np.linalg.norm(ta - a_des)      # écart vrai à la place visée
        lat_err = float(ta @ perp)                  # décalage latéral vrai (+ = à gauche du cap)
        brg_err = math.degrees(wrap(math.atan2(ta[1], ta[0]) - math.atan2(back[1], back[0])))
        logw.writerow([round(time.time() - t_start, 2), np.linalg.norm(ta), np.linalg.norm(a),
                       np.linalg.norm(a - ta), dir2, np.linalg.norm(ve[1]),
                       np.linalg.norm(ve[2]), uout.get(2, 0), yaw_err,
                       place_err, lat_err, brg_err])

        time.sleep(max(0, t_next - time.time()))
    logf.close()
    for s in DRONES:
        send_vel(s, 0, 0, 0, yaw_cmd)

def goto_slow(s, lat, lon, alt, vmax):
    """Va vers un point GPS à vitesse plafonnée. Cap laissé à l'autopilote."""
    leader_stop.clear()
    def run():
        while not leader_stop.is_set():
            if s not in pos:
                break
            lat0, lon0, h = pos[s]
            dn = (lat - lat0) * 111320
            de = (lon - lon0) * 111320 * math.cos(math.radians(lat0))
            dist = math.hypot(dn, de)
            if dist < 1.0:
                break
            k = min(vmax, 0.5 * dist) / dist
            vd = max(-1.0, min(1.0, 0.3 * (h - alt)))
            send_vel(s, dn * k, de * k, vd)
            time.sleep(0.1)
        send_vel(s, 0, 0, 0)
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
        print("Les drones doivent être armés et en vol."); return
    request_streams([REF] + DRONES)
    time.sleep(1)
    if REF not in yaw_now:
        print("Pas d'ATTITUDE reçu du leader : la place visée est indéfinie, suivi annulé."); return
    for s in DRONES: set_mode(s, 4)                 # GUIDED
    follow_stop.clear()
    follow_thread = threading.Thread(target=follow_loop, args=(d, alt), daemon=True)
    follow_thread.start()
    print(f"Suivi actif : {d} m derrière le leader, alt {alt} m, cap = celui du leader.")

def do_unfollow():
    follow_stop.set()
    print("Suivi arrêté.")

HELP = """Commandes :
  status                           état des drones, caps et distance 1-2
  takeoff [alt]                    suiveur(s) : GUIDED + armement + décollage (défaut 10 m)
  takeoff1 <id> [alt]              arme et décolle un seul drone (ex. le leader 1)
  goto <id> <lat> <lon> [vmax=0.6] [alt=10]   va à un point GPS (vitesse plafonnée)
  stop                             arrête le goto en cours
  follow [distance=5] [alt=10]     le suiveur se place derrière le leader, même cap
  unfollow                         arrête le suivi
  form <line|column|v|diag> [espacement=10] [alt=10]
  place <id> <nord> <est> [alt]    position relative à l'ancre (m)
  rtl | land                       retour maison / atterrissage (suiveurs)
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
        elif c == 'takeoff1':
            do_takeoff_one(int(a[0]), float(a[1]) if len(a) > 1 else 10)
        elif c == 'form':
            do_form(a[0] if a else '', float(a[1]) if len(a) > 1 else 10,
                    float(a[2]) if len(a) > 2 else 10)
        elif c == 'place':
            do_place(int(a[0]), float(a[1]), float(a[2]),
                     float(a[3]) if len(a) > 3 else 10)
        elif c == 'goto':
            goto_slow(int(a[0]), float(a[1]), float(a[2]),
                      float(a[4]) if len(a) > 4 else 10,
                      float(a[3]) if len(a) > 3 else 0.6)
        elif c == 'stop':
            leader_stop.set()
        elif c == 'follow':
            do_follow(float(a[0]) if a else 5, float(a[1]) if len(a) > 1 else 10)
        elif c == 'unfollow':
            do_unfollow()
        elif c == 'rtl':
            follow_stop.set(); leader_stop.set()
            for s in DRONES: set_mode(s, 6)
        elif c == 'land':
            follow_stop.set(); leader_stop.set()
            for s in DRONES: set_mode(s, 9)
        elif c in ('quit', 'exit'): break
        else: print(HELP)
    except (IndexError, ValueError):
        print("Arguments invalides.\n" + HELP)