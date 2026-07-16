#!/usr/bin/env python3
"""
Analise do conjunto de validacao do Hydrone (Camada 1).
Extrai ciclos reais baseados em arm/disarm e gera figuras com
padrao cientifico (IEEE) em formato PDF.
"""
import csv
import glob
import os
import statistics as stats

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import seaborn as sns

DATA_DIR = os.path.expanduser('~/hydrone_ws/data')
OUT_DIR = os.path.expanduser('~/hydrone_ws/results')
FIGS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'figs')
N = 40
TARGET_ALT_M = 2.0

EXCLUDE_BASENAMES = {'run_20260713_105026'}
VALIDATION_RUN_GLOB = os.path.join(DATA_DIR, 'run_20260715_*')

IEEE_COL_IN = 3.5

# Configuracoes de plotagem padrao cientifico
plt.rcParams.update({
    'font.size': 9,
    'font.family': 'serif',
    'font.serif': ['Nimbus Roman', 'Liberation Serif', 'Times New Roman', 'Times', 'DejaVu Serif'],
    'mathtext.fontset': 'stix',
    'axes.labelsize': 9,
    'xtick.labelsize': 9,
    'ytick.labelsize': 9,
    'legend.fontsize': 7.5,
    'pdf.fonttype': 42,
})

def load_csv(path, cols):
    with open(path) as f:
        r = csv.reader(f)
        next(r)
        return [tuple(float(row[c]) for c in cols) for row in r]

def rolling_var(imu_rows, n=N):
    out, window = [], []
    for t, az in imu_rows:
        window.append(az)
        if len(window) > n: window.pop(0)
        if len(window) == n:
            m = sum(window) / n
            v = sum((a - m) ** 2 for a in window) / n
            out.append((t, v))
    return out

def find_touchdown(odom_rows, disarm_t):
    window = [(t, z, vz) for t, z, vz in odom_rows if t <= disarm_t]
    window.sort(key=lambda r: r[0])
    i = len(window) - 1
    if i < 0 or not (window[i][1] < 0.15 and abs(window[i][2]) < 0.05):
        return None
    start = window[i][0]
    while i >= 0 and window[i][1] < 0.15 and abs(window[i][2]) < 0.05:
        start = window[i][0]
        i -= 1
    return start

def real_arm_disarm_pairs(armed_rows):
    pairs, armed_state, t_arm = [], 0, None
    for t, v in armed_rows:
        v = int(v)
        if v == 1 and armed_state == 0: t_arm = t
        elif v == 0 and armed_state == 1 and t_arm is not None:
            pairs.append((t_arm, t))
            t_arm = None
        armed_state = v
    if t_arm is not None: pairs.append((t_arm, None))
    return pairs

def detect_time_before(land_rows, disarm_t):
    prev, last_rise = None, None
    for t, v in land_rows:
        v = int(v)
        if v == 1 and prev == 0 and t <= disarm_t: last_rise = t
        prev = v
    return last_rise

def analyze_run(run_dir):
    odom = load_csv(os.path.join(run_dir, 'odom.csv'), [0, 3, 6])
    armed = load_csv(os.path.join(run_dir, 'armed.csv'), [0, 1])
    land = load_csv(os.path.join(run_dir, 'land_det.csv'), [0, 1])
    imu = load_csv(os.path.join(run_dir, 'imu.csv'), [0, 3])
    motor = load_csv(os.path.join(run_dir, 'motor_out.csv'), [0, 1, 2, 3, 4])
    motor_mean = [(t, sum([m1, m2, m3, m4]) / 4) for t, m1, m2, m3, m4 in motor]
    var_series = rolling_var(imu)
    
    cycles = []
    for t_arm, t_disarm in real_arm_disarm_pairs(armed):
        if t_disarm is None:
            cycles.append({'complete': False})
            continue
        touchdown_t = find_touchdown(odom, t_disarm)
        detect_t = detect_time_before(land, t_disarm)
        cycles.append({
            'run': os.path.basename(run_dir), 'complete': True,
            't_arm': t_arm, 't_disarm': t_disarm,
            'touchdown_t': touchdown_t, 'detect_t': detect_t,
            'latency_s': (detect_t - touchdown_t) if (touchdown_t and detect_t) else None
        })
    return cycles, odom, var_series, motor_mean

def plot_spaghetti_altitude(complete_cycles, per_run_odom):
    fig, ax = plt.subplots(figsize=(IEEE_COL_IN, 2.6))
    
    GRID_DT = 0.05
    z_cycles = []
    
    # Extrai e alinha todas as trajetorias em t=0 (momento do arm)
    for c in complete_cycles:
        odom = per_run_odom[c['run']]
        t0 = c['t_arm']
        seg = [(t - t0, z) for t, z, vz in odom if t0 <= t <= c['t_disarm'] + 1.0]
        if seg:
            ts, zs = zip(*seg)
            z_cycles.append((np.array(ts), np.array(zs)))
            # Plot individual lines (Spaghetti)
            ax.plot(ts, zs, color='tab:blue', alpha=0.15, linewidth=0.8)

    # Calcula e plota a media global
    t_max = max(ts[-1] for ts, _ in z_cycles)
    grid = np.linspace(0.0, t_max, int(round(t_max / GRID_DT)) + 1)
    z_mat = np.full((len(z_cycles), len(grid)), np.nan)
    for i, (ts, zs) in enumerate(z_cycles):
        m = grid <= ts[-1]
        z_mat[i, m] = np.interp(grid[m], ts, zs)
    
    z_mean = np.nanmean(z_mat, axis=0)
    ax.plot(grid, z_mean, color='navy', linewidth=1.5, label='Mean Trajectory (N=30 runs)')
    ax.axhline(TARGET_ALT_M, color='gray', linestyle=':', linewidth=1.2, label=f'Target Altitude ({TARGET_ALT_M}m)')

    ax.set_xlabel('Time since arm [s]')
    ax.set_ylabel('Altitude z [m]')
    ax.set_xlim(0, 20) # Ajuste dependendo do tempo medio do seu ciclo
    ax.grid(True, linestyle=':', alpha=0.4)
    ax.legend(loc='lower left', fontsize=7, framealpha=0.9)

    fig.tight_layout()
    fig.savefig(os.path.join(FIGS_DIR, 'fig2_altitude_spaghetti.pdf'), bbox_inches='tight')
    plt.close(fig)

def plot_latency_distribution(latencies):
    fig, ax = plt.subplots(figsize=(IEEE_COL_IN, 2.0))
    
    # Boxplot base para estatisticas (quartis)
    sns.boxplot(x=latencies, ax=ax, width=0.4, color='lightblue', fliersize=0, boxprops=dict(alpha=0.6))
    # Swarmplot para mostrar cada ciclo individual (N=120)
    sns.stripplot(x=latencies, ax=ax, color='navy', alpha=0.7, size=4, jitter=0.2)

    ax.set_xlabel('Detection Latency [s]')
    ax.set_title(f'Water-Surface Landing Detection Latency (n={len(latencies)} cycles)', fontsize=8)
    ax.grid(True, axis='x', linestyle=':', alpha=0.4)
    
    fig.tight_layout()
    fig.savefig(os.path.join(FIGS_DIR, 'fig3_latency_distribution.pdf'), bbox_inches='tight')
    plt.close(fig)

def plot_detection_signals(example_var, example_motor, example_cycle):
    WINDOW_PRE, WINDOW_POST = 5.0, 3.5
    t0 = example_cycle['touchdown_t']
    detect_rel = example_cycle['detect_t'] - t0
    
    fig, (axv, axu) = plt.subplots(2, 1, sharex=True, figsize=(IEEE_COL_IN, 3.0))
    vseg = [(t - t0, v) for t, v in example_var if t0 - WINDOW_PRE <= t <= t0 + WINDOW_POST]
    useg = [(t - t0, u) for t, u in example_motor if t0 - WINDOW_PRE <= t <= t0 + WINDOW_POST]
    vt, vv = zip(*vseg)
    ut, uu = zip(*useg)

    # Painel Variancia
    axv.plot(vt, vv, color='tab:blue', linewidth=1.2)
    axv.axhline(0.20, color='gray', linestyle='--', label=r'Threshold $\tau_\sigma$ = 0.20')
    axv.axvline(0, color='tab:green', linestyle='--', label='Physical Touchdown')
    axv.axvline(detect_rel, color='tab:red', linestyle='--', label='Detection Trigger')
    axv.set_ylabel(r'$\sigma^2_{a_z}$ [m$^2$/s$^4$]')
    axv.set_xlim(-WINDOW_PRE, WINDOW_POST)
    axv.grid(True, linestyle=':', alpha=0.4)
    axv.legend(fontsize=6.5, loc='upper right')

    # Painel Motor
    axu.plot(ut, uu, color='tab:orange', linewidth=1.2)
    axu.axhline(0.30, color='gray', linestyle='--', label=r'Threshold $\tau_u$ = 0.30')
    axu.axvline(0, color='tab:green', linestyle='--')
    axu.axvline(detect_rel, color='tab:red', linestyle='--')
    axu.set_ylabel(r'Mean Motor Output $\bar{u}$')
    axu.set_xlabel('Time relative to touchdown [s]')
    axu.grid(True, linestyle=':', alpha=0.4)
    axu.legend(fontsize=6.5, loc='upper right')

    fig.tight_layout()
    fig.savefig(os.path.join(FIGS_DIR, 'fig4_detection_signals.pdf'), bbox_inches='tight')
    plt.close(fig)

def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    os.makedirs(FIGS_DIR, exist_ok=True)
    
    run_dirs = sorted(d for d in glob.glob(VALIDATION_RUN_GLOB)
                      if os.path.isdir(d) and os.path.basename(d) not in EXCLUDE_BASENAMES)
    
    all_cycles = []
    per_run_odom = {}
    example_var = example_motor = example_run = None
    
    for run_dir in run_dirs:
        cycles, odom, var_series, motor_mean = analyze_run(run_dir)
        all_cycles.extend(cycles)
        per_run_odom[os.path.basename(run_dir)] = odom
        if example_var is None and any(c['complete'] for c in cycles):
            example_var, example_motor = var_series, motor_mean
            example_cycle = next(c for c in cycles if c['complete'] and c['latency_s'])

    complete = [c for c in all_cycles if c['complete']]
    latencies = [c['latency_s'] for c in complete if c['latency_s'] is not None]

    print(f'Total Runs Analyzed: {len(run_dirs)}')
    print(f'Total Complete Cycles: {len(complete)}')
    
    # 1. Plot Spaghetti Altitude
    plot_spaghetti_altitude(complete, per_run_odom)
    
    # 2. Plot Latency Distribution
    if latencies:
        plot_latency_distribution(latencies)
        print(f'Latency - Mean: {stats.mean(latencies):.3f}s | Std: {stats.pstdev(latencies):.3f}s')

    # 3. Plot Detection Signals
    if example_var:
        plot_detection_signals(example_var, example_motor, example_cycle)

    print(f'\nAll scientific figures generated and saved as PDF in: {FIGS_DIR}')

if __name__ == '__main__':
    main()