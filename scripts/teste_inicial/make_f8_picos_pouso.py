#!/usr/bin/env python3
"""F8 -- figura didatica isolada: picos inerciais, pouso vs ruido de voo.

Nao mexe em nenhum arquivo congelado do Teste Inicial (fase ja fechada).
Le os mesmos logs/CSVs que ja alimentam make_figures_suite.py (via
make_results_impact.py), NENHUM numero escrito a mao -- toda amplitude,
instante e classificacao vem de find_peaks sobre a serie |Acc|-g crua e da
referencia independente de toque (touchdown_ref_altmotor, altitude+motor,
NAO a feature de impacto sob teste).

Ponto de metodo: log_37_c1 (agua suave) tem um transiente de voo (~41 m/s^2
de |Acc|, t~224s) MAIOR que o pico real do toque (~17.6 m/s^2, t~247.4s,
ver docstring de touchdown_reference.py). Um detector que decide por
amplitude de pico, sem uma referencia externa de quando o toque de fato
aconteceu, nao tem como distinguir os dois. log_37_c2 (agua firme) e o
contraste: la o pico do toque E o maior do ciclo.

O pico de "pouso" desta figura e escolhido dentro da janela de disparo
valida ja definida em make_results_impact.check_firing (t_ref -
REGIME_GAP_S ate t_disarm + TOUCHDOWN_POST_MARGIN_S) -- mesma janela usada
na Tarefa 2 para julgar se uma feature disparou no toque, para as duas
analises ficarem consistentes."""
import csv
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.signal import find_peaks

from impact_features import build_feature_context
from make_results_impact import CYCLES, RESULTS_DIR, REGIME_GAP_S, cid, load_cycle

FIGS_DIR = os.path.join(RESULTS_DIR, 'figs')
os.makedirs(FIGS_DIR, exist_ok=True)

BLUE, RED, DARK, GREEN, GRAY = '#2b6cb0', '#c53030', '#333333', '#2f855a', '#888888'

TARGET_CYCLES = ['log_37_c1', 'log_37_c2']
PISO = 1.0  # piso baixo (m/s^2 de desvio de g) para find_peaks -- so filtra ruido de amostra a amostra
MIN_PEAK_DISTANCE_S = 0.25  # distancia minima entre picos, evita contar o mesmo tranco 2x
TOUCHDOWN_POST_MARGIN_S = 2.0  # mesma margem pos-desarme de check_firing (make_results_impact.py)

FOOTER_NOTE = ('O pico do pouso e identificado pela referencia independente de altitude+motor\n'
               '(touchdown_ref_altmotor.py). Um detector que ve so a amplitude dos picos nao teria\n'
               'essa informacao e nao consegue distinguir o pouso dos demais trancos.')


def _load():
    cycles = {}
    contexts = {}
    for c in CYCLES:
        if cid(c) not in TARGET_CYCLES:
            continue
        loaded = load_cycle(c)
        cycles[cid(loaded)] = loaded
        contexts[cid(loaded)] = build_feature_context(loaded['imu_acc'], loaded['acc_mag'], loaded['att'])
    return cycles, contexts


def _detect_peaks(dev_series):
    """dev_series: [(t, |Acc|-g)] ordenada. Retorna listas paralelas
    (ts_peak, vs_peak) para todo pico local acima de PISO."""
    dev_series = sorted(dev_series)
    ts = [t for t, _ in dev_series]
    vs = [v for _, v in dev_series]
    dt_med = sorted(ts[i + 1] - ts[i] for i in range(len(ts) - 1))[len(ts) // 2]
    distance = max(1, round(MIN_PEAK_DISTANCE_S / dt_med))
    idx, _ = find_peaks(vs, height=PISO, distance=distance)
    return [ts[i] for i in idx], [vs[i] for i in idx]


def _classify(ts_peak, vs_peak, t_ref, t_disarm):
    """Retorna (i_touchdown, i_maior): indices em ts_peak/vs_peak do pico do
    pouso (maior amplitude DENTRO da janela de disparo valida em torno de
    t_ref) e do maior pico do ciclo inteiro."""
    window_start = t_ref - REGIME_GAP_S
    window_end = t_disarm + TOUCHDOWN_POST_MARGIN_S
    in_window = [i for i, t in enumerate(ts_peak) if window_start <= t <= window_end]
    i_touchdown = max(in_window, key=lambda i: vs_peak[i]) if in_window else None
    i_maior = max(range(len(vs_peak)), key=lambda i: vs_peak[i]) if vs_peak else None
    return i_touchdown, i_maior


def f8_picos_pouso_vs_ruido(cycles, contexts, rows_out):
    for cyc_key in TARGET_CYCLES:
        c = cycles[cyc_key]
        ctx = contexts[cyc_key]
        t_ref = c['ref']['t_ref']
        if t_ref is None:
            continue
        dev = ctx['acc_dev_g']
        ts_peak, vs_peak = _detect_peaks(dev)
        i_touchdown, i_maior = _classify(ts_peak, vs_peak, t_ref, c['t_disarm'])

        for i, (t_p, v_p) in enumerate(zip(ts_peak, vs_peak)):
            rows_out.append({
                'ciclo': cyc_key, 't_pico': t_p, 'amplitude': v_p,
                'eh_pouso': i == i_touchdown, 'maior_do_ciclo': i == i_maior,
            })

        t0 = c['t_arm']
        ts = [t - t0 for t, _ in dev]
        vs = [v for _, v in dev]

        fig, ax = plt.subplots(figsize=(10, 5.5))
        ax.plot(ts, vs, color=BLUE, lw=0.7, alpha=0.8, label='|Acc| - g (bruto)')
        ax.set_ylim(top=max(vs) * 1.3)  # espaco para as anotacoes de seta nao colidirem com o titulo

        ax.scatter([ts_peak[i] - t0 for i in range(len(ts_peak)) if i not in (i_touchdown, i_maior)],
                   [vs_peak[i] for i in range(len(ts_peak)) if i not in (i_touchdown, i_maior)],
                   s=70, facecolors='none', edgecolors=GRAY, linewidths=1.3, zorder=3,
                   label=f'picos locais acima do piso ({PISO:.1f} m/s^2), n={len(ts_peak)}')

        if i_touchdown is not None:
            ax.scatter([ts_peak[i_touchdown] - t0], [vs_peak[i_touchdown]], s=180,
                       facecolors='none', edgecolors=RED, linewidths=2.2, zorder=5,
                       label='pouso (pela referencia externa)')
            ax.annotate('pouso (pela referencia\nexterna altitude+motor)',
                       xy=(ts_peak[i_touchdown] - t0, vs_peak[i_touchdown]),
                       xytext=(15, 18), textcoords='offset points', fontsize=8, color=RED,
                       arrowprops=dict(arrowstyle='->', color=RED, lw=1.2))

        if i_maior is not None and i_maior != i_touchdown:
            ax.annotate('maior pico != pouso',
                       xy=(ts_peak[i_maior] - t0, vs_peak[i_maior]),
                       xytext=(15, -22), textcoords='offset points', fontsize=9,
                       color=DARK, fontweight='bold',
                       arrowprops=dict(arrowstyle='->', color=DARK, lw=1.4))
        elif i_maior is not None:
            ax.scatter([ts_peak[i_maior] - t0], [vs_peak[i_maior]], s=180,
                       facecolors='none', edgecolors=GREEN, linewidths=1.6, zorder=4)

        ax.axvline(t_ref - t0, color=DARK, ls=':', lw=1.2, label='touchdown_ref (altitude+motor)')
        ax.axvline(c['t_disarm'] - t0, color='#999', ls='-.', lw=1.0, label='desarme')

        ax.set_xlabel('t - t_arm  [s]')
        ax.set_ylabel('|Acc| - g  [m/s^2]  (bruto, sem janela)')
        subtitle = ('caso didatico: transiente de voo maior que o pico do pouso'
                   if cyc_key == 'log_37_c1' else
                   'caso de contraste: aqui o pico do pouso e de fato o maior')
        ax.set_title(f'F8 -- O pouso e um pico entre varios, e nem sempre o maior\n'
                    f'{cyc_key} ({c["surface"]}) -- {subtitle}')
        ax.legend(fontsize=7.5, loc='upper left')
        fig.text(0.5, 0.005, FOOTER_NOTE, ha='center', va='bottom', fontsize=7.5, color='#444')
        fig.tight_layout(rect=(0, 0.06, 1, 1))
        fig.savefig(os.path.join(FIGS_DIR, f'F8_picos_pouso_vs_ruido_{cyc_key}.pdf'))
        plt.close(fig)


def write_picos_csv(rows):
    path = os.path.join(RESULTS_DIR, 'picos.csv')
    header = ['ciclo', 't_pico', 'amplitude', 'eh_pouso', 'maior_do_ciclo']
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=header)
        w.writeheader()
        for r in rows:
            w.writerow(r)
    return path


def main():
    cycles, contexts = _load()
    rows = []
    f8_picos_pouso_vs_ruido(cycles, contexts, rows)
    print('F8 -> F8_picos_pouso_vs_ruido_log_37_c1.pdf (principal), '
         'F8_picos_pouso_vs_ruido_log_37_c2.pdf (contraste)')
    csv_path = write_picos_csv(rows)
    print(f'picos.csv ({len(rows)} linhas) -> {csv_path}')


if __name__ == '__main__':
    main()
