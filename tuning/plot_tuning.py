#!/usr/bin/env python3
"""Gera o plot de tuning para o run representativo (run_20260707_150756)."""
import csv
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

RUN = '/home/aline/hydrone_ws/data/run_20260707_150756'
N = 40
TAU_SIGMA = 0.20
TAU_U = 0.30

T0, T1 = 1783447793.0, 1783447812.0  # janela em torno da descida/pouso
TOUCHDOWN_T = 1783447805.801
DETECT_NEW_T = 1783447806.901
DISARM_T = 1783447807.431


def load_csv(path, cols):
    with open(path) as f:
        r = csv.reader(f)
        next(r)
        return [tuple(float(row[c]) for c in cols) for row in r]


imu = load_csv(f'{RUN}/imu.csv', [0, 3])
motor_raw = load_csv(f'{RUN}/motor_out.csv', [0, 1, 2, 3, 4])
motor = [(t, (m1 + m2 + m3 + m4) / 4) for t, m1, m2, m3, m4 in motor_raw]

var_series = []
window = []
for t, az in imu:
    window.append(az)
    if len(window) > N:
        window.pop(0)
    if len(window) == N:
        m = sum(window) / N
        v = sum((a - m) ** 2 for a in window) / N
        var_series.append((t, v))

var_t = [t - TOUCHDOWN_T for t, v in var_series if T0 <= t <= T1]
var_v = [v for t, v in var_series if T0 <= t <= T1]
mot_t = [t - TOUCHDOWN_T for t, u in motor if T0 <= t <= T1]
mot_u = [u for t, u in motor if T0 <= t <= T1]

fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 6), sharex=True)

ax1.plot(var_t, var_v, color='#2b6cb0', lw=1.2, label='var(az)')
ax1.axhline(TAU_SIGMA, color='#c53030', ls='--', lw=1.3, label=f'tau_sigma = {TAU_SIGMA}')
ax1.axvline(0.0, color='#333', ls=':', lw=1.0, label='touchdown (t=0)')
ax1.axvline(DETECT_NEW_T - TOUCHDOWN_T, color='#2f855a', ls='-.', lw=1.3,
            label=f'deteccao (novos thresholds, t={DETECT_NEW_T-TOUCHDOWN_T:+.2f}s)')
ax1.set_ylabel('var(az)  [m2/s4]')
ax1.set_ylim(-0.02, 0.35)
ax1.text(0.98, 0.92, 'pico de impacto (~4 m2/s4) fora de escala,\ncortado para legibilidade',
         transform=ax1.transAxes, ha='right', va='top', fontsize=7, color='#555')
ax1.legend(loc='center right', fontsize=8)
ax1.set_title('Tuning do land_detector — run_20260707_150756 (pouso real completo)')

ax2.plot(mot_t, mot_u, color='#2b6cb0', lw=1.2, label='u_mean (m1..m4)')
ax2.axhline(TAU_U, color='#c53030', ls='--', lw=1.3, label=f'tau_u = {TAU_U}')
ax2.axvline(0.0, color='#333', ls=':', lw=1.0, label='touchdown (t=0)')
ax2.axvline(DETECT_NEW_T - TOUCHDOWN_T, color='#2f855a', ls='-.', lw=1.3, label='deteccao (novos thresholds)')
ax2.axvline(DISARM_T - TOUCHDOWN_T, color='#805ad5', ls=':', lw=1.3, label='auto-disarm ArduPilot')
ax2.set_ylabel('u_mean  [0..1]')
ax2.set_xlabel('t - touchdown  [s]')
ax2.legend(loc='upper right', fontsize=8)

fig.tight_layout()
fig.savefig('/home/aline/hydrone_ws/tuning/tuning_plot.png', dpi=150)
print('Plot salvo em tuning_plot.png')
