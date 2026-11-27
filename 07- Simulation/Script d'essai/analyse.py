import sys
import numpy as np, pandas as pd
import matplotlib; matplotlib.use('Agg')          # pas de fenêtre : on sauvegarde un PNG
import matplotlib.pyplot as plt

D = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
df = pd.read_csv('follow_log.csv')
s = df[df.t > 10]                                 # on ignore le transitoire initial

print("Erreur de distance (vraies distances GPS, consigne %.1f m)" % D)
for c in ['d21', 'd31', 'd23']:
    e = s[c] - D
    print(f"  {c}: moyenne {e.mean():+.2f} m | RMS {np.sqrt((e**2).mean()):.2f} m | max {e.abs().max():.2f} m")
print(f"Distance minimale entre drones : {df[['d21','d31','d23']].min().min():.2f} m")
print(f"Observateur : erreur position 2 = {s.obs_err2.mean():.2f} m, 3 = {s.obs_err3.mean():.2f} m, "
      f"direction 2 = {s.dir2.abs().mean():.0f} deg")
print(f"Saturation vitesse (u2 > 0.95*max) : {(s.u2 > 0.95 * df.u2.max()).mean()*100:.0f} % du temps")

fig, ax = plt.subplots(4, 1, figsize=(10, 11), sharex=True)
for c in ['d21', 'd31', 'd23']: ax[0].plot(df.t, df[c], label=c)
ax[0].axhline(D, color='k', ls='--', label='consigne'); ax[0].set_ylabel('distance (m)'); ax[0].legend()
ax[1].plot(df.t, df.obs_err2, label='err pos 2'); ax[1].plot(df.t, df.obs_err3, label='err pos 3')
ax[1].set_ylabel('erreur observateur (m)'); ax[1].legend()
ax[2].plot(df.t, df.dir2); ax[2].set_ylabel('erreur direction 2 (deg)')
ax[3].plot(df.t, df.v1, label='leader'); ax[3].plot(df.t, df.v2, label='drone 2'); ax[3].plot(df.t, df.v3, label='drone 3')
ax[3].set_ylabel('vitesse (m/s)'); ax[3].set_xlabel('t (s)'); ax[3].legend()
plt.tight_layout(); plt.savefig('resultat.png', dpi=100)