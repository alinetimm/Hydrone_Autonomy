#!/usr/bin/env python3
"""Analise do conjunto de validacao (Camada 1, detector nativo do ArduPilot
HABILITADO -- sessoes geradas por run_validation_batch.py).

Metodologia de touchdown/latencia identica a tuning/analyze_tuning.py
(mesma find_touchdown: varre de tras para frente a partir do desarme REAL
confirmado em armed.csv, achando o inicio do trecho sustentado com z<0.15m
e |vz|<0.05m/s). A diferenca aqui e que cada run pode conter VARIOS ciclos
completos (a FSM cicla sozinha via auto_start=True), entao primeiro
segmenta cada run em ciclos usando as bordas reais de armed.csv (0->1 e o
1->0 seguinte) -- NAO usa o rotulo DISARMED da propria FSM como fonte de
verdade, porque ja vimos neste projeto que a FSM pode declarar DISARMED
sem o ArduPilot ter aceitado o comando de desarme de verdade.

Runs excluidas da analise (nao fazem parte deste conjunto de validacao):
  - run_20260713_105026: teste do detector nativo DESABILITADO (outro
    experimento, ver NATIVE_LAND_DETECTOR_DISABLED_TEST.md)
  - data/_smoke_tests_batch_script/: testes de calibracao do proprio
    script de bateria, parametros nao-finais (10s/25s de espera de SITL)
  - runs de 2026-07-07 (run_20260707_*): sao os dados do TUNING_REPORT.md
    (13 ciclos hover com bug de latch ainda presente + 3 pousos manuais),
    anteriores ao fix ef6a8be e a este conjunto de validacao dedicado.
"""
import csv
import glob
import os
import statistics as stats

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

DATA_DIR = os.path.expanduser('~/hydrone_ws/data')
OUT_DIR = os.path.expanduser('~/hydrone_ws/results')
N = 40  # janela do land_detector.py

EXCLUDE_BASENAMES = {'run_20260713_105026'}
VALIDATION_RUN_GLOB = os.path.join(DATA_DIR, 'run_20260715_*')

plt.rcParams.update({'font.size': 8, 'font.family': 'sans-serif'})


def load_csv(path, cols):
    with open(path) as f:
        r = csv.reader(f)
        next(r)
        return [tuple(float(row[c]) for c in cols) for row in r]


def rolling_var(imu_rows, n=N):
    out = []
    window = []
    for t, az in imu_rows:
        window.append(az)
        if len(window) > n:
            window.pop(0)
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
    """Segmenta ciclos por bordas REAIS de armed.csv (ground truth do
    ArduPilot), nao pelo rotulo DISARMED da FSM. Retorna lista de
    (t_arm, t_disarm); t_disarm=None se a sessao terminou ainda armada
    (ciclo incompleto, cortado pelo fim da janela de captura)."""
    pairs = []
    armed_state = 0
    t_arm = None
    for t, v in armed_rows:
        v = int(v)
        if v == 1 and armed_state == 0:
            t_arm = t
        elif v == 0 and armed_state == 1 and t_arm is not None:
            pairs.append((t_arm, t))
            t_arm = None
        armed_state = v
    if t_arm is not None:
        pairs.append((t_arm, None))
    return pairs


def detect_time_before(land_rows, disarm_t):
    """Ultima transicao 0->1 de land_detected antes do desarme real."""
    prev = None
    last_rise = None
    for t, v in land_rows:
        v = int(v)
        if v == 1 and prev == 0 and t <= disarm_t:
            last_rise = t
        prev = v
    return last_rise


def analyze_run(run_dir):
    odom = load_csv(os.path.join(run_dir, 'odom.csv'), [0, 3, 6])
    armed = load_csv(os.path.join(run_dir, 'armed.csv'), [0, 1])
    land = load_csv(os.path.join(run_dir, 'land_det.csv'), [0, 1])
    imu = load_csv(os.path.join(run_dir, 'imu.csv'), [0, 3])
    motor = load_csv(os.path.join(run_dir, 'motor_out.csv'), [0, 1, 2, 3, 4])
    motor_mean = [(t, (m1 + m2 + m3 + m4) / 4) for t, m1, m2, m3, m4 in motor]
    var_series = rolling_var(imu)

    cycles = []
    for t_arm, t_disarm in real_arm_disarm_pairs(armed):
        if t_disarm is None:
            cycles.append({'run': os.path.basename(run_dir), 'complete': False,
                            't_arm': t_arm, 't_disarm': None})
            continue
        touchdown_t = find_touchdown(odom, t_disarm)
        detect_t = detect_time_before(land, t_disarm)
        peak_z = max((z for t, z, vz in odom if t_arm <= t <= t_disarm), default=None)
        cycles.append({
            'run': os.path.basename(run_dir), 'complete': True,
            't_arm': t_arm, 't_disarm': t_disarm,
            'touchdown_t': touchdown_t, 'detect_t': detect_t,
            'latency_s': (detect_t - touchdown_t) if (touchdown_t and detect_t) else None,
            'latency_disarm_s': t_disarm - touchdown_t if touchdown_t else None,
            'peak_alt_m': peak_z,
        })
    return cycles, odom, var_series, motor_mean


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    run_dirs = sorted(d for d in glob.glob(VALIDATION_RUN_GLOB)
                       if os.path.isdir(d) and os.path.basename(d) not in EXCLUDE_BASENAMES)
    assert run_dirs, f'nenhuma run encontrada em {VALIDATION_RUN_GLOB}'

    all_cycles = []
    per_run_odom = {}
    example_var = example_motor = example_run = None
    for run_dir in run_dirs:
        cycles, odom, var_series, motor_mean = analyze_run(run_dir)
        all_cycles.extend(cycles)
        per_run_odom[os.path.basename(run_dir)] = odom
        if example_var is None and any(c['complete'] for c in cycles):
            example_var, example_motor, example_run = var_series, motor_mean, cycles

    complete = [c for c in all_cycles if c['complete']]
    incomplete = [c for c in all_cycles if not c['complete']]
    valid_latency = [c for c in complete if c['latency_s'] is not None]

    n_runs = len(run_dirs)
    n_runs_with_cycle = len({c['run'] for c in complete})
    n_cycles = len(complete)

    print(f'Runs: {n_runs} (glob={VALIDATION_RUN_GLOB})')
    print(f'Runs com >=1 ciclo completo (real arm->disarm): {n_runs_with_cycle}/{n_runs}')
    print(f'Ciclos completos totais: {n_cycles}')
    print(f'Ciclos incompletos (sessao terminou armada): {len(incomplete)}')
    if valid_latency:
        lat = [c['latency_s'] for c in valid_latency]
        print(f'Latencia deteccao->desarme? nao -- latencia touchdown->deteccao: '
              f'mean={stats.mean(lat):.3f}s std={stats.pstdev(lat):.3f}s '
              f'min={min(lat):.3f}s max={max(lat):.3f}s (n={len(lat)})')

    # --- tab2_timing.csv: uma linha por ciclo completo ---
    with open(os.path.join(OUT_DIR, 'tab2_timing.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['run', 't_arm', 't_disarm', 'touchdown_t', 'detect_t',
                    'latency_s', 'peak_alt_m'])
        for c in complete:
            w.writerow([c['run'], c['t_arm'], c['t_disarm'], c['touchdown_t'],
                        c['detect_t'], c['latency_s'], c['peak_alt_m']])

    # --- tab3_detection.csv: resumo agregado (so pymavlink -- AP_DDS nao
    # implementado neste repo, ver EVIDENCE_MANIFEST.md) ---
    with open(os.path.join(OUT_DIR, 'tab3_detection.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['backend', 'n_runs', 'n_runs_success', 'n_cycles',
                    'latency_mean_s', 'latency_std_s', 'latency_min_s',
                    'latency_max_s', 'n_cycles_no_detection'])
        lat = [c['latency_s'] for c in valid_latency]
        n_no_detect = len([c for c in complete if c['latency_s'] is None])
        w.writerow(['pymavlink', n_runs, n_runs_with_cycle, n_cycles,
                    stats.mean(lat) if lat else '', stats.pstdev(lat) if lat else '',
                    min(lat) if lat else '', max(lat) if lat else '', n_no_detect])
        w.writerow(['AP_DDS', 'NAO IMPLEMENTADO', '', '', '', '', '', '', ''])

    # --- fig2: perfil de altitude de todos os ciclos completos, alinhados
    # pelo instante de arm real (t=0) ---
    fig, ax = plt.subplots(figsize=(8.5 / 2.54, 6 / 2.54))
    for c in complete:
        odom = per_run_odom[c['run']]
        t0 = c['t_arm']
        seg = [(t - t0, z) for t, z, vz in odom if t0 <= t <= c['t_disarm'] + 1.0]
        if seg:
            ts, zs = zip(*seg)
            ax.plot(ts, zs, linewidth=0.5, alpha=0.5, color='tab:blue')
    ax.set_xlabel('Time since arm [s]')
    ax.set_ylabel('Altitude z [m]')
    ax.set_title(f'Altitude profile -- {n_cycles} ciclos completos, {n_runs} runs',
                 fontsize=7)
    ax.grid(True, linestyle=':', alpha=0.4)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT_DIR, 'fig2_altitude_profile.pdf'))
    fig.savefig(os.path.join(OUT_DIR, 'fig2_altitude_profile.png'), dpi=300)
    plt.close(fig)

    # --- fig3: sinais de deteccao (var(az), u_mean) em torno de um
    # touchdown real de exemplo, com os thresholds e o instante de
    # deteccao marcados -- mesmo estilo do TUNING_REPORT.md ---
    if example_run:
        example_cycle = next(c for c in example_run if c['complete'] and c['latency_s'])
        t0 = example_cycle['touchdown_t']
        fig, (axv, axu) = plt.subplots(2, 1, sharex=True,
                                        figsize=(8.5 / 2.54, 6 / 2.54))
        vseg = [(t - t0, v) for t, v in example_var if t0 - 5 <= t <= t0 + 5]
        useg = [(t - t0, u) for t, u in example_motor if t0 - 5 <= t <= t0 + 5]
        if vseg:
            vt, vv = zip(*vseg)
            axv.plot(vt, vv, color='tab:blue', linewidth=0.8)
        axv.axhline(0.20, color='gray', linestyle='--', linewidth=0.6, label='tau_sigma')
        axv.axvline(0, color='tab:green', linestyle='--', linewidth=0.8, label='touchdown')
        axv.axvline(example_cycle['detect_t'] - t0, color='tab:red', linestyle='--',
                    linewidth=0.8, label='detect')
        axv.set_ylabel('var(az)', fontsize=7)
        axv.legend(fontsize=5.5)
        if useg:
            ut, uu = zip(*useg)
            axu.plot(ut, uu, color='tab:orange', linewidth=0.8)
        axu.axhline(0.30, color='gray', linestyle='--', linewidth=0.6)
        axu.axvline(0, color='tab:green', linestyle='--', linewidth=0.8)
        axu.axvline(example_cycle['detect_t'] - t0, color='tab:red', linestyle='--',
                    linewidth=0.8)
        axu.set_ylabel('u_mean', fontsize=7)
        axu.set_xlabel('Time since touchdown [s]')
        fig.suptitle(f'Detection signals -- exemplo real ({example_cycle["run"]})',
                     fontsize=7)
        fig.tight_layout()
        fig.savefig(os.path.join(OUT_DIR, 'fig3_detection_signals.pdf'))
        fig.savefig(os.path.join(OUT_DIR, 'fig3_detection_signals.png'), dpi=300)
        plt.close(fig)

    print(f'\nSalvo: {OUT_DIR}/fig2_altitude_profile.{{pdf,png}}, '
          f'fig3_detection_signals.{{pdf,png}}, tab2_timing.csv, tab3_detection.csv')


if __name__ == '__main__':
    main()
