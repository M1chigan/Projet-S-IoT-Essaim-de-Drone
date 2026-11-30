import sys
import numpy as np, pandas as pd
import matplotlib; matplotlib.use('Agg')          # pas de fenêtre : on sauvegarde un PNG
import matplotlib.pyplot as plt

# Usage : python3 analyse.py [distance_consigne=5] [vitesse_max=3.5] [t_transitoire=20]
D = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
VMAX = float(sys.argv[2]) if len(sys.argv) > 2 else 3.5
T0 = float(sys.argv[3]) if len(sys.argv) > 3 else 20.0

df = pd.read_csv('follow_log.csv')
s = df[df.t > T0]                                 # on ignore le transitoire initial
if len(s) < 5:
    sys.exit(f"Pas assez de données après t > {T0:.0f} s ({len(df)} lignes au total).")
has_pos = all(c in df for c in ('place_err', 'lat_err', 'brg_err'))

print("Erreur de distance (vraie distance GPS, consigne %.1f m)" % D)
e = s.d21 - D
print(f"  global       : moyenne {e.mean():+.2f} m | RMS {np.sqrt((e**2).mean()):.2f} m | max {e.abs().max():.2f} m")
mv = s[s.v1 > 0.3]
if len(mv):
    em = mv.d21 - D
    print(f"  en mouvement : moyenne {em.mean():+.2f} m | RMS {np.sqrt((em**2).mean()):.2f} m | max {em.abs().max():.2f} m")
print(f"Distance minimale : {df.d21.min():.2f} m")

if has_pos:
    print("Placement derrière le leader (vrai, GPS)")
    print(f"  écart à la place visée : moyenne {s.place_err.mean():.2f} m | max {s.place_err.max():.2f} m")
    print(f"  décalage latéral       : moyenne {s.lat_err.mean():+.2f} m | |max| {s.lat_err.abs().max():.2f} m")
    print(f"  angle vs 'derrière'    : |moy| {s.brg_err.abs().mean():.1f} deg | max {s.brg_err.abs().max():.0f} deg")
    if len(mv):
        print(f"  en mouvement           : écart place moyen {mv.place_err.mean():.2f} m | latéral |moy| {mv.lat_err.abs().mean():.2f} m")

slope = np.polyfit(s.t, s.dir2, 1)[0]
print(f"Observateur : erreur position = {s.obs_err2.mean():.2f} m (max {s.obs_err2.max():.2f}) | "
      f"direction : |moy| {s.dir2.abs().mean():.1f} deg, max {s.dir2.abs().max():.0f} deg, "
      f"dérive {slope*60:+.1f} deg/min")

yaw = s.yaw_err.dropna() if 'yaw_err' in s else pd.Series(dtype=float)
if len(yaw):
    print(f"Cap suiveur vs leader : |moy| {yaw.abs().mean():.1f} deg | max {yaw.abs().max():.0f} deg")
else:
    print("Cap : pas de yaw_err exploitable (ATTITUDE non reçu ?)")

print(f"Saturation vitesse (u2 > 0.95*{VMAX}) : {(s.u2 > 0.95 * VMAX).mean()*100:.0f} % du temps")

n = 6 if has_pos else 5
fig, ax = plt.subplots(n, 1, figsize=(10, 2.6 * n + 1), sharex=True)
ax[0].plot(df.t, df.d21, label='d21 (vraie)')
ax[0].plot(df.t, df.e21, label='e21 (estimée)', alpha=0.6)
ax[0].axhline(D, color='k', ls='--', label='consigne')
ax[0].set_ylabel('distance (m)'); ax[0].legend()
ax[1].plot(df.t, df.obs_err2, label='err pos 2')
ax[1].set_ylabel('erreur observateur (m)'); ax[1].legend()
ax[2].plot(df.t, df.dir2); ax[2].set_ylabel('erreur direction (deg)')
ax[3].plot(df.t, df.yaw_err); ax[3].axhline(0, color='k', lw=0.5)
ax[3].set_ylabel('écart de cap 2-1 (deg)')
k = 4
if has_pos:
    ax[4].plot(df.t, df.lat_err, label='décalage latéral (+ = gauche)')
    ax[4].plot(df.t, df.place_err, label='écart à la place visée', alpha=0.7)
    ax[4].axhline(0, color='k', lw=0.5)
    ax[4].set_ylabel('placement (m)'); ax[4].legend()
    k = 5
ax[k].plot(df.t, df.v1, label='leader'); ax[k].plot(df.t, df.v2, label='drone 2')
ax[k].set_ylabel('vitesse (m/s)'); ax[k].set_xlabel('t (s)'); ax[k].legend()
plt.tight_layout(); plt.savefig('resultat.png', dpi=100)
print("Graphique : resultat.png")