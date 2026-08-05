#!/usr/bin/env python3
"""Script unico do Teste Inicial (replay offline contra logs .BIN reais),
per PLANO_TESTES_DETECTOR_HW.md. Gera todos os artefatos de
results/teste_inicial/ e figuras a partir de dado real -- nenhum numero
escrito a mao.

Pre-requisito ja cumprido antes de rodar isto: scripts/teste_inicial/
prove_equivalence.py passou contra >=1 sessao SITL (replay_detector.py
reproduz land_detector.py congelado dentro de 1 amostra).

process_data.py nao existe neste repositorio (diagnostico confirmado com
o usuario em 2026-08-03); a referencia de toque usa
touchdown_reference.py, reimplementado a partir da descricao do proprio
plano, e documentado como limitacao no RESULTS.md -- nao e uma fonte
independente no nivel de video/rangefinder/sensor de molhamento.
"""
import csv
import os
import statistics as stats
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from extract_bin_log import N_MOTORS, acc_magnitude, arm_disarm_cycles, extract
from replay_detector import DEFAULT_T_SETTLE, DEFAULT_TAU_SIGMA, DEFAULT_TAU_U, simulate
from touchdown_reference import find_touchdown_ref, rolling_variance_seconds

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
RESULTS_DIR = os.path.join(REPO_ROOT, 'results', 'teste_inicial')
DOCS_DIR = os.path.join(REPO_ROOT, 'docs', 'teste_inicial')
FIGS_DIR = os.path.join(RESULTS_DIR, 'figs')

LOGS = {
    'log_37': '/home/aline/Experimento_Hydrone/Simula-o_USV_HUAUV/log_37_UnknownDate.bin',
    'log_38': '/home/aline/Experimento_Hydrone/Simula-o_USV_HUAUV/log_38_UnknownDate.bin',
}

TAU_SIGMA_GRID = [0.05, 0.10, 0.15, 0.20, 0.25, 0.30, 0.40, 0.50, 0.75, 1.0, 1.5, 2.0, 3.0]
TAU_U_GRID = [0.10, 0.15, 0.20, 0.25, 0.30, 0.40, 0.50, 0.60, 0.75]
T_SETTLE = DEFAULT_T_SETTLE
TOUCHDOWN_WINDOW_S = 0.8
POST_DISARM_MARGIN_S = 5.0
DESCIDA_WINDOW_S = 2.0  # janela antes do touchdown_ref classificada como 'descida'


def cycle_id(log_id, idx):
    return f'{log_id}_c{idx}'


def load_all_cycles():
    """Retorna lista de dicts: log_id, idx, t_arm, t_disarm, imu_az,
    imu_acc, motor_mean, acc_mag (tudo ja recortado com folga de
    POST_DISARM_MARGIN_S para ver o assentamento apos o desarme)."""
    out = []
    for log_id, path in LOGS.items():
        data = extract(path, n_motors=N_MOTORS)
        cycles = arm_disarm_cycles(data['armed'])
        acc_mag_full = acc_magnitude(data['imu_acc'])
        idx = 0
        for t_arm, t_disarm in cycles:
            if t_disarm is None:
                continue
            idx += 1
            t_end = t_disarm + POST_DISARM_MARGIN_S
            imu_az = [(t, a) for t, a in data['imu_az'] if t_arm <= t <= t_end]
            motor_mean = [(t, m) for t, m in data['motor_mean'] if t_arm <= t <= t_end]
            acc_mag = [(t, a) for t, a in acc_mag_full if t_arm <= t <= t_end]
            if len(imu_az) < 40:
                continue
            rate_hz = _estimate_rate(imu_az)
            t_ref, v_peak = find_touchdown_ref(acc_mag, motor_mean, t_arm, t_disarm,
                                                window_s=TOUCHDOWN_WINDOW_S)
            out.append({
                'log_id': log_id, 'idx': idx, 'cycle': cycle_id(log_id, idx),
                't_arm': t_arm, 't_disarm': t_disarm, 't_end': t_end,
                'imu_az': imu_az, 'motor_mean': motor_mean, 'acc_mag': acc_mag,
                'rate_hz': rate_hz, 'touchdown_ref_t': t_ref, 'var_peak': v_peak,
            })
    return out


def _estimate_rate(series):
    ts = [t for t, _ in series]
    if len(ts) < 2:
        return None
    diffs = sorted(ts[i + 1] - ts[i] for i in range(len(ts) - 1))
    med = diffs[len(diffs) // 2]
    return 1.0 / med if med > 0 else None


def run_sweep(cycles):
    rows = []
    for c in cycles:
        if c['touchdown_ref_t'] is None:
            continue
        for tau_sigma in TAU_SIGMA_GRID:
            for tau_u in TAU_U_GRID:
                replayed = simulate(c['imu_az'], c['motor_mean'], [(c['t_arm'], True)],
                                     tau_sigma=tau_sigma, tau_u=tau_u, t_settle=T_SETTLE)
                edges = [t for t, _, d in replayed if d]
                # bordas de subida apenas (mesma logica de rising_edges,
                # inline para nao reprocessar a lista de tuplas)
                rising = []
                prev = False
                for t, _, d in replayed:
                    if d and not prev:
                        rising.append(t)
                    prev = d

                t_ref = c['touchdown_ref_t']
                false_pos = any(t < t_ref for t in rising)
                after = [t for t in rising if t >= t_ref]
                first_detect_t = after[0] if after else None
                false_neg = first_detect_t is None
                latency_s = (first_detect_t - t_ref) if first_detect_t is not None else None

                rows.append({
                    'log_id': c['cycle'], 'tau_sigma': tau_sigma, 'tau_u': tau_u,
                    't_settle': T_SETTLE, 'window_mode': 'samples', 'window_val': 40,
                    'n_detections': len(rising), 'first_detect_t': first_detect_t,
                    'touchdown_ref_t': t_ref, 'latency_s': latency_s,
                    'false_pos_before_touchdown': false_pos, 'false_neg': false_neg,
                })
    return rows


def write_sweep_csv(rows):
    path = os.path.join(RESULTS_DIR, 'sweep_thresholds.csv')
    header = ['log_id', 'tau_sigma', 'tau_u', 't_settle', 'window_mode', 'window_val',
              'n_detections', 'first_detect_t', 'touchdown_ref_t', 'latency_s',
              'false_pos_before_touchdown', 'false_neg']
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=header)
        w.writeheader()
        for r in rows:
            w.writerow(r)
    return path


def regime_stats(cycles):
    """var(az) e u_mean por regime (voo/descida/pos_toque), usando a
    MESMA janela do detector congelado (40 amostras) para var(az) -- e o
    sinal que o detector realmente ve, nao |Acc| (esse e' so da
    referencia de toque)."""
    rows = []
    for c in cycles:
        if c['touchdown_ref_t'] is None:
            continue
        t_ref = c['touchdown_ref_t']
        az = c['imu_az']
        motor = dict()
        motor_sorted = sorted(c['motor_mean'])

        def motor_at(t):
            val = 1.0
            for tm, m in motor_sorted:
                if tm > t:
                    break
                val = m
            return val

        # var(az) por amostra usando janela de 40 amostras (rolling, causal)
        from collections import deque
        buf = deque(maxlen=40)
        regime_samples = {'voo': {'var': [], 'u': []},
                           'descida': {'var': [], 'u': []},
                           'pos_toque': {'var': [], 'u': []}}
        for t, a in sorted(az):
            buf.append(a)
            if len(buf) < 40:
                continue
            m = sum(buf) / len(buf)
            v = sum((x - m) ** 2 for x in buf) / len(buf)
            u = motor_at(t)
            if t < t_ref - DESCIDA_WINDOW_S:
                regime = 'voo'
            elif t < t_ref:
                regime = 'descida'
            else:
                regime = 'pos_toque'
            regime_samples[regime]['var'].append(v)
            regime_samples[regime]['u'].append(u)

        for regime, d in regime_samples.items():
            n = len(d['var'])
            if n == 0:
                continue
            rows.append({
                'log_id': c['cycle'], 'regime': regime, 'n': n,
                'var_az_min': min(d['var']), 'var_az_max': max(d['var']),
                'var_az_mean': stats.mean(d['var']),
                'var_az_std': stats.pstdev(d['var']) if n > 1 else 0.0,
                'u_mean_min': min(d['u']), 'u_mean_max': max(d['u']),
                'u_mean_mean': stats.mean(d['u']),
                'u_mean_std': stats.pstdev(d['u']) if n > 1 else 0.0,
            })
    return rows


def write_regime_csv(rows):
    path = os.path.join(RESULTS_DIR, 'regime_stats.csv')
    header = ['log_id', 'regime', 'n', 'var_az_min', 'var_az_max', 'var_az_mean',
              'var_az_std', 'u_mean_min', 'u_mean_max', 'u_mean_mean', 'u_mean_std']
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=header)
        w.writeheader()
        for r in rows:
            w.writerow(r)
    return path


def window_sensitivity(cycles):
    rows = []
    for c in cycles:
        if c['touchdown_ref_t'] is None or c['rate_hz'] is None:
            continue
        fs = c['rate_hz']
        window_samples_fixed = 40
        window_seconds_equiv = window_samples_fixed / 50.0  # 0.8s -- premissa de projeto (SITL a 50Hz)
        window_samples_at_real_rate = max(3, round(window_seconds_equiv * fs))

        def latency_for(window_n):
            replayed = simulate(c['imu_az'], c['motor_mean'], [(c['t_arm'], True)],
                                 window_n=window_n, tau_sigma=DEFAULT_TAU_SIGMA,
                                 tau_u=DEFAULT_TAU_U, t_settle=T_SETTLE)
            prev = False
            for t, _, d in replayed:
                if d and not prev and t >= c['touchdown_ref_t']:
                    return t - c['touchdown_ref_t']
                prev = d
            return None

        lat_samples_win = latency_for(window_samples_fixed)
        lat_seconds_win = latency_for(window_samples_at_real_rate)
        delta = (None if lat_samples_win is None or lat_seconds_win is None
                 else lat_samples_win - lat_seconds_win)
        rows.append({
            'log_id': c['cycle'], 'fs_hz': round(fs, 2),
            'window_samples': window_samples_fixed,
            'window_seconds': window_seconds_equiv,
            'latency_samples_win_s': lat_samples_win,
            'latency_seconds_win_s': lat_seconds_win,
            'delta_s': delta,
        })
    return rows


def write_window_csv(rows):
    path = os.path.join(RESULTS_DIR, 'window_sensitivity.csv')
    header = ['log_id', 'fs_hz', 'window_samples', 'window_seconds',
              'latency_samples_win_s', 'latency_seconds_win_s', 'delta_s']
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=header)
        w.writeheader()
        for r in rows:
            w.writerow(r)
    return path


def write_series_and_figures(cycles):
    os.makedirs(FIGS_DIR, exist_ok=True)
    for c in cycles:
        if c['touchdown_ref_t'] is None:
            continue
        t_ref = c['touchdown_ref_t']
        replayed = simulate(c['imu_az'], c['motor_mean'], [(c['t_arm'], True)],
                             tau_sigma=DEFAULT_TAU_SIGMA, tau_u=DEFAULT_TAU_U, t_settle=T_SETTLE)
        az_sorted = sorted(c['imu_az'])
        motor_sorted = sorted(c['motor_mean'])

        def az_at(t):
            val = 0.0
            for tm, a in az_sorted:
                if tm > t:
                    break
                val = a
            return val

        def motor_at(t):
            val = 1.0
            for tm, m in motor_sorted:
                if tm > t:
                    break
                val = m
            return val

        path = os.path.join(RESULTS_DIR, f'series_{c["cycle"]}.csv')
        with open(path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t_rel', 'az', 'var_az', 'u_mean', 'land_detected_ref',
                        'land_detected_replay'])
            for t, var, detected in replayed:
                w.writerow([t - t_ref, az_at(t), var if var is not None else '',
                            motor_at(t), int(t >= t_ref), int(detected)])

        # figura
        ts = [t - t_ref for t, _, _ in replayed]
        varz = [v for _, v, _ in replayed]
        det = [int(d) for _, _, d in replayed]
        u = [motor_at(t) for t, _, _ in replayed]

        fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(7, 5))
        ax1.plot(ts, varz, color='tab:blue', linewidth=1.0, label='var(az) replay')
        ax1.axhline(DEFAULT_TAU_SIGMA, color='gray', linestyle='--',
                    label=f'tau_sigma={DEFAULT_TAU_SIGMA}')
        ax1.axvline(0, color='tab:green', linestyle='--', label='touchdown_ref (pico |Acc|)')
        ax1.set_ylabel('var(az) [m^2/s^4]')
        ax1.set_yscale('log')
        ax1.legend(fontsize=7)
        ax1.set_title(f'{c["cycle"]} (fs~{c["rate_hz"]:.1f}Hz, dur={c["t_disarm"]-c["t_arm"]:.1f}s)')

        ax2.plot(ts, u, color='tab:orange', linewidth=1.0, label='u_mean (motor)')
        ax2.axhline(DEFAULT_TAU_U, color='gray', linestyle='--', label=f'tau_u={DEFAULT_TAU_U}')
        ax2b = ax2.twinx()
        ax2b.step(ts, det, color='tab:red', linewidth=1.0, where='post', alpha=0.6,
                  label='land_detected (replay)')
        ax2b.set_ylim(-0.1, 1.3)
        ax2.set_xlabel('Time since touchdown_ref [s]')
        ax2.set_ylabel('u_mean')
        ax2b.set_ylabel('land_detected')
        ax2.legend(fontsize=7, loc='upper left')
        ax2b.legend(fontsize=7, loc='upper right')
        fig.tight_layout()
        fig.savefig(os.path.join(FIGS_DIR, f'{c["cycle"]}.pdf'))
        plt.close(fig)


def write_regime_histogram(regime_rows, cycles_raw):
    """Histograma de var(az) por regime, sobrepondo voo x pos_toque (pega
    as amostras brutas, nao so o resumo estatistico)."""
    import numpy as np
    from collections import deque

    voo_vals, pos_vals = [], []
    for c in cycles_raw:
        if c['touchdown_ref_t'] is None:
            continue
        t_ref = c['touchdown_ref_t']
        buf = deque(maxlen=40)
        for t, a in sorted(c['imu_az']):
            buf.append(a)
            if len(buf) < 40:
                continue
            m = sum(buf) / len(buf)
            v = sum((x - m) ** 2 for x in buf) / len(buf)
            if t < t_ref - DESCIDA_WINDOW_S:
                voo_vals.append(v)
            elif t >= t_ref:
                pos_vals.append(v)

    fig, ax = plt.subplots(figsize=(6, 4))
    bins = np.logspace(-4, 2, 60)
    if voo_vals:
        ax.hist(voo_vals, bins=bins, alpha=0.5, label=f'voo (n={len(voo_vals)})', color='tab:blue')
    if pos_vals:
        ax.hist(pos_vals, bins=bins, alpha=0.5, label=f'pos_toque (n={len(pos_vals)})', color='tab:red')
    ax.axvline(DEFAULT_TAU_SIGMA, color='gray', linestyle='--', label=f'tau_sigma={DEFAULT_TAU_SIGMA}')
    ax.set_xscale('log')
    ax.set_xlabel('var(az) [m^2/s^4]')
    ax.set_ylabel('contagem de amostras (janela de 40)')
    ax.legend(fontsize=8)
    ax.set_title('Distribuicao de var(az): voo vs pos_toque (dado real, log_37/log_38)')
    fig.tight_layout()
    fig.savefig(os.path.join(FIGS_DIR, 'histogram_var_az_by_regime.pdf'))
    plt.close(fig)
    return len(voo_vals), len(pos_vals)


def main():
    os.makedirs(RESULTS_DIR, exist_ok=True)
    os.makedirs(DOCS_DIR, exist_ok=True)

    cycles = load_all_cycles()
    print(f'Ciclos completos extraidos: {len(cycles)}')
    for c in cycles:
        print(f"  {c['cycle']}: dur={c['t_disarm']-c['t_arm']:.1f}s fs~{c['rate_hz']:.1f}Hz "
              f"touchdown_ref={c['touchdown_ref_t']}")

    sweep_rows = run_sweep(cycles)
    sweep_path = write_sweep_csv(sweep_rows)
    print(f'sweep_thresholds.csv: {len(sweep_rows)} linhas -> {sweep_path}')

    regime_rows = regime_stats(cycles)
    regime_path = write_regime_csv(regime_rows)
    print(f'regime_stats.csv: {len(regime_rows)} linhas -> {regime_path}')

    window_rows = window_sensitivity(cycles)
    window_path = write_window_csv(window_rows)
    print(f'window_sensitivity.csv: {len(window_rows)} linhas -> {window_path}')

    write_series_and_figures(cycles)
    print(f'series_<cycle>.csv e figuras -> {RESULTS_DIR}, {FIGS_DIR}')

    n_voo, n_pos = write_regime_histogram(regime_rows, cycles)
    print(f'histogram_var_az_by_regime.pdf: voo n={n_voo} pos_toque n={n_pos}')

    return cycles, sweep_rows, regime_rows, window_rows


if __name__ == '__main__':
    main()
