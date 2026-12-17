#!/usr/bin/env python3
"""Grafica el error en pixeles (y de rumbo) del ultimo registro de visual_servo -> PNG de evidencia.

    python3 plot_error.py                    # usa el CSV mas reciente de ~/servo_logs
    python3 plot_error.py ruta/servo_X.csv
"""
import csv
import glob
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

path = sys.argv[1] if len(sys.argv) > 1 else max(glob.glob(os.path.expanduser('~/servo_logs/*.csv')))
rows = list(csv.DictReader(open(path)))
t = [float(r['t']) for r in rows]
dist = [float(r['dist_px']) for r in rows]
err = [math.degrees(float(r['err_rad'])) for r in rows]
tgt = [int(r['target']) for r in rows]

fig, (a1, a2) = plt.subplots(2, 1, sharex=True, figsize=(9, 6))
a1.plot(t, dist)
a1.set_ylabel('distancia al ArUco (px)')
a1.grid(True)
a2.plot(t, err, color='tab:red')
a2.set_ylabel('error de rumbo (deg)')
a2.set_xlabel('t (s)')
a2.grid(True)
for i in range(1, len(tgt)):                       # linea vertical al cambiar de objetivo
    if tgt[i] != tgt[i - 1]:
        for a in (a1, a2):
            a.axvline(t[i], color='gray', ls='--')
        a1.text(t[i], max(dist) * 0.9, 'ArUco %d' % tgt[i], rotation=90, va='top')
a1.set_title(os.path.basename(path))
out = path.replace('.csv', '.png')
fig.savefig(out, dpi=120, bbox_inches='tight')
print('Guardado', out)
