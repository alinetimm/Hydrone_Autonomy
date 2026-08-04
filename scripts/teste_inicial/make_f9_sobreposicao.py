#!/usr/bin/env python3
"""Tarefa 4 da expansao do dataset: F9, sobreposicao das 4 transicoes suaves
de agua (mesma campanha, mesmo dia) alinhadas no touchdown_ref (t=0), feature
acc_dev_from_g_max (w=0.5s, mesma da Tarefa 3/F1/F2/F3/F4b), cada curva com o
proprio limiar por-ciclo (P99 do voo do proprio ciclo) marcado.

Reusa a mesma carga/analise de dado da Tarefa 3 (make_reteste_expandido.py) --
nao reimplementa nada, so plota o que analyze_cycle() ja calcula. Nenhum
numero escrito a mao."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from impact_features import FEATURES, build_feature_context
from make_reteste_expandido import RESULTS_DIR, W_FEATURE_S, WATER_CYCLES, _load_inventario_times, load_water_cycle

FIGS_DIR = os.path.join(RESULTS_DIR, 'figs')
os.makedirs(FIGS_DIR, exist_ok=True)

BLUE, RED, DARK, GREEN, ORANGE = '#2b6cb0', '#c53030', '#333333', '#2f855a', '#dd6b20'
STYLES = {
    ('log_37', 'c1'): dict(color=RED, ls='-', label='log_37_c1 (alta)'),
    ('log_37', 'c2'): dict(color=BLUE, ls='-', label='log_37_c2 (confirmada)'),
    ('log_36', 'c7'): dict(color=GREEN, ls='-', label='log_36_c7 (alta)'),
    ('log_36', 'c2'): dict(color=ORANGE, ls='--', label='log_36_c2 (confianca MEDIA -- ver ressalva)'),
}

WINDOW_BEFORE_S = 4.0
WINDOW_AFTER_S = 5.0


def main():
    times = _load_inventario_times()
    fig, ax = plt.subplots(figsize=(10, 6))

    for spec in WATER_CYCLES:
        log_id, ciclo_idx = spec['log_id'], spec['ciclo_idx']
        t_arme, t_disarme = times[(log_id, ciclo_idx)]
        c = load_water_cycle(log_id, ciclo_idx, t_arme, t_disarme)
        t_ref = c['ref']['t_ref']
        if t_ref is None:
            continue

        ctx = build_feature_context(c['imu_acc'], c['acc_mag'], c['att'])
        series = FEATURES['acc_dev_from_g_max']['compute'](ctx, W_FEATURE_S)
        from make_results_impact import regime_series, threshold_candidate
        voo, _ = regime_series(series, t_arme, t_ref, t_disarme, c['t_end'])
        thr = threshold_candidate([v for _, v in voo])

        style = STYLES[(log_id, ciclo_idx)]
        window = [(t - t_ref, v) for t, v in series if -WINDOW_BEFORE_S <= t - t_ref <= WINDOW_AFTER_S]
        if window:
            ax.plot([t for t, _ in window], [v for _, v in window],
                    color=style['color'], ls=style['ls'], lw=1.4, alpha=0.9, label=style['label'])
        if thr is not None:
            ax.axhline(thr, color=style['color'], ls=':', lw=1.1, alpha=0.7)

    ax.axvline(0.0, color=DARK, ls=':', lw=1.3, label='touchdown_ref (t=0, altitude+motor)')
    ax.set_yscale('log')
    ax.set_xlabel('t - touchdown_ref  [s]')
    ax.set_ylabel('acc_dev_from_g_max (w=0.5s)  [m/s^2]  (escala log)')
    ax.set_title('F9 -- Sobreposicao das 4 transicoes suaves (MESMA campanha, mesmo dia)\n'
                'linhas pontilhadas = limiar por-ciclo (P99 do proprio ruido de voo)')
    ax.legend(fontsize=8, loc='upper right')

    footer = ('4 ciclos de agua, TODOS da mesma campanha e mesmo dia, TODOS descidas suaves --\n'
             'consistencia dentro de uma campanha, NAO replicacao entre sessoes independentes.\n'
             'log_36_c2 (confianca MEDIA): o sinal de decaimento do transiente apontou solo na '
             'classificacao (Tarefa 2); incluido aqui com ressalva, nao como agua de confianca plena.')
    fig.text(0.5, 0.005, footer, ha='center', va='bottom', fontsize=7.5, color='#444')
    fig.tight_layout(rect=(0, 0.09, 1, 1))

    out_path = os.path.join(FIGS_DIR, 'F9_sobreposicao_4_transicoes.pdf')
    fig.savefig(out_path)
    plt.close(fig)
    print(f'F9 -> {out_path}')


if __name__ == '__main__':
    main()
