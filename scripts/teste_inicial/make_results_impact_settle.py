#!/usr/bin/env python3
"""Script unico da Tarefa 4: sweep do detector de duas etapas
(impact_settle_detector.py) sobre os 4 ciclos, primario = os 2 de agua
como UMA condicao. Gera results/teste_inicial/sweep_impact_settle.csv e
figuras. Nenhum numero escrito a mao.

Etapa A: acc_dev_from_g_max (feature recomendada e aprovada na Tarefa 2).
Etapa B: settle_mode='motor' (ū<tau_u sustentado) -- e o que a Tarefa 3
aprovou para os dois ciclos de agua. Uma comparacao suplementar com
'motor_and_movement' e impressa a parte (nao no CSV principal, que segue
exatamente o esquema pedido) para ver se a confirmacao alternativa muda o
veredito -- ver ressalva de divergencia do LDET nativo em GATE_MOTOR_AGUA.md.
"""
import csv
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from impact_features import FEATURES, build_feature_context
from impact_settle_detector import simulate
from make_results_impact import CYCLES, RESULTS_DIR, cid, load_cycle

FIGS_DIR2 = os.path.join(RESULTS_DIR, 'figs_impact_settle')

TAU_IMPACT_GRID = [1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0]
TAU_U_GRID = [0.15, 0.20, 0.25, 0.30, 0.40]
T_SETTLE_GRID = [0.3, 0.5, 1.0, 1.5]
W_S_GRID = [0.3, 0.5, 0.8, 1.2]
MOVEMENT_FLOOR_RATIO = 1.0 / 3.0  # movement_floor = tau_impact/3, so usado no settle_mode alternativo
FEATURE_NAME = 'acc_dev_from_g_max'
LATENCY_GATE_S = 2.0


def run_sweep(cycles, contexts, settle_mode='motor'):
    rows = []
    for c in cycles:
        ctx = contexts[cid(c)]
        t_ref = c['ref']['t_ref']
        t_disarm = c['t_disarm']
        for w in W_S_GRID:
            feature_series = FEATURES[FEATURE_NAME]['compute'](ctx, w)
            for tau_impact in TAU_IMPACT_GRID:
                for tau_u in TAU_U_GRID:
                    for t_settle_s in T_SETTLE_GRID:
                        movement_floor = tau_impact * MOVEMENT_FLOOR_RATIO
                        state = simulate(feature_series, c['motor_mean'], tau_impact, tau_u,
                                          t_settle_s, movement_floor, settle_mode=settle_mode)
                        t_impact = state.t_impact
                        t_land = state.t_land
                        latency_impact = (t_impact - t_ref) if (t_impact is not None and t_ref is not None) else None
                        latency_land = (t_land - t_ref) if (t_land is not None and t_ref is not None) else None
                        false_pos = (t_impact is not None and t_ref is not None
                                     and t_impact < t_ref - 1.0)
                        false_neg = t_land is None
                        rows.append({
                            'log_id': c['log_id'], 'cycle': c['cycle'],
                            'tau_impact': tau_impact, 'tau_u': tau_u,
                            't_settle_s': t_settle_s, 'w_s': w,
                            't_impact': t_impact, 't_land': t_land,
                            'touchdown_ref_t': t_ref,
                            'latency_impact_s': latency_impact, 'latency_land_s': latency_land,
                            'false_pos_before_touchdown': false_pos, 'false_neg': false_neg,
                        })
    return rows


def write_csv(rows, path):
    header = ['log_id', 'cycle', 'tau_impact', 'tau_u', 't_settle_s', 'w_s',
              't_impact', 't_land', 'touchdown_ref_t', 'latency_impact_s',
              'latency_land_s', 'false_pos_before_touchdown', 'false_neg']
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=header)
        w.writeheader()
        for r in rows:
            w.writerow(r)


def analyze(rows, cycles):
    """Existe (tau_impact, tau_u, t_settle_s, w_s) com 0 falso positivo, 0
    falso negativo e latencia de land < 2s nos ciclos de agua?"""
    water_cycles = {cid(c) for c in cycles if c['surface'] == 'agua'}
    by_combo = {}
    for r in rows:
        key = (r['tau_impact'], r['tau_u'], r['t_settle_s'], r['w_s'])
        by_combo.setdefault(key, []).append(r)

    passing = []
    for combo, rs in by_combo.items():
        water_rs = [r for r in rs if f"{r['log_id']}_{r['cycle']}" in water_cycles]
        if len(water_rs) != len(water_cycles):
            continue
        any_fp = any(r['false_pos_before_touchdown'] for r in water_rs)
        any_fn = any(r['false_neg'] for r in water_rs)
        lats = [r['latency_land_s'] for r in water_rs if r['latency_land_s'] is not None]
        if any_fp or any_fn or len(lats) != len(water_rs):
            continue
        max_lat = max(lats)
        if max_lat < LATENCY_GATE_S:
            passing.append((combo, max_lat, water_rs))
    return passing


def write_figures(cycles, contexts):
    os.makedirs(FIGS_DIR2, exist_ok=True)
    tau_impact, tau_u, t_settle_s, w = 2.0, 0.30, 0.5, 0.5
    for c in cycles:
        ctx = contexts[cid(c)]
        t_ref = c['ref']['t_ref']
        feature_series = FEATURES[FEATURE_NAME]['compute'](ctx, w)
        movement_floor = tau_impact * MOVEMENT_FLOOR_RATIO
        state = simulate(feature_series, c['motor_mean'], tau_impact, tau_u,
                          t_settle_s, movement_floor, settle_mode='motor')

        fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(7, 5))
        base_t = t_ref if t_ref is not None else c['t_arm']
        fts = [t - base_t for t, _ in feature_series]
        fvs = [v for _, v in feature_series]
        ax1.plot(fts, fvs, linewidth=0.9, label=FEATURE_NAME)
        ax1.axhline(tau_impact, color='gray', linestyle='--', label=f'tau_impact={tau_impact}')
        if state.t_impact is not None:
            ax1.axvline(state.t_impact - base_t, color='tab:orange', linestyle='--', label='t_impact')
        if t_ref is not None:
            ax1.axvline(0, color='tab:green', linestyle='--', label='touchdown_ref')
        ax1.set_yscale('log')
        ax1.legend(fontsize=6)
        ax1.set_title(f'{cid(c)} ({c["surface"]})')

        mts = [t - base_t for t, _ in c['motor_mean']]
        mvs = [m for _, m in c['motor_mean']]
        ax2.plot(mts, mvs, linewidth=0.9, color='tab:red', label='u_mean')
        ax2.axhline(tau_u, color='gray', linestyle='--', label=f'tau_u={tau_u}')
        if state.t_land is not None:
            ax2.axvline(state.t_land - base_t, color='tab:purple', linestyle='--', label='t_land')
        ax2.set_xlabel('t - touchdown_ref [s]')
        ax2.legend(fontsize=6)
        fig.tight_layout()
        fig.savefig(os.path.join(FIGS_DIR2, f'impact_settle_{cid(c)}.pdf'))
        plt.close(fig)


def main():
    os.makedirs(RESULTS_DIR, exist_ok=True)
    cycles = [load_cycle(c) for c in CYCLES]
    contexts = {cid(c): build_feature_context(c['imu_acc'], c['acc_mag'], c['att']) for c in cycles}

    rows_motor = run_sweep(cycles, contexts, settle_mode='motor')
    path = os.path.join(RESULTS_DIR, 'sweep_impact_settle.csv')
    write_csv(rows_motor, path)
    print(f'sweep_impact_settle.csv (settle_mode=motor): {len(rows_motor)} linhas -> {path}')

    passing = analyze(rows_motor, cycles)
    print(f'\nCombinacoes com 0 FP, 0 FN, latencia de land < {LATENCY_GATE_S}s nos ciclos de agua: '
          f'{len(passing)} / {len(TAU_IMPACT_GRID)*len(TAU_U_GRID)*len(T_SETTLE_GRID)*len(W_S_GRID)}')
    for combo, max_lat, water_rs in sorted(passing, key=lambda x: x[1])[:10]:
        tau_impact, tau_u, t_settle_s, w = combo
        print(f'  tau_impact={tau_impact} tau_u={tau_u} t_settle_s={t_settle_s} w_s={w} '
              f'-> max_latency_land={max_lat:.2f}s')

    # comparacao suplementar: settle_mode='motor_and_movement' nos mesmos ciclos de agua
    rows_mixed = run_sweep(cycles, contexts, settle_mode='motor_and_movement')
    passing_mixed = analyze(rows_mixed, cycles)
    print(f'\n[suplementar] Com settle_mode=motor_and_movement: '
          f'{len(passing_mixed)} combinacoes passam o mesmo criterio (agua).')

    write_figures(cycles, contexts)
    print(f'\nFiguras -> {FIGS_DIR2}')

    return cycles, rows_motor, passing, rows_mixed, passing_mixed


if __name__ == '__main__':
    main()
