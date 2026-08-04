#!/usr/bin/env python3
"""Suite de 7 figuras que fecha o Teste Inicial, padrao visual de
tuning/plot_tuning.py (paleta, estilo de linha, layout de paineis
empilhados). Le SO dos CSVs em results/teste_inicial/ (ou recomputa das
mesmas fontes de log que os geraram) -- nenhum dado embutido no codigo.
Figuras F4/F5 (sim_energia.csv, sim_estado_mar.csv) sao SINTETICAS,
marcadas como tal no titulo/legenda."""
import csv
import os
import sys
from collections import defaultdict

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from impact_features import FEATURES, build_feature_context
from make_results_impact import CYCLES, RESULTS_DIR, cid, load_cycle
from make_results_settle import MOTOR_TAU_U
from settle_criteria import _oscillation_amplitude_causal, b3_atitude_em_banda

FIGS_DIR = os.path.join(RESULTS_DIR, 'figs')
os.makedirs(FIGS_DIR, exist_ok=True)

BLUE, RED, DARK, GREEN, PURPLE, ORANGE = '#2b6cb0', '#c53030', '#333333', '#2f855a', '#805ad5', '#dd6b20'


def _read_csv(name):
    with open(os.path.join(RESULTS_DIR, name)) as f:
        return list(csv.DictReader(f))


def _load_cycles():
    cycles = [load_cycle(c) for c in CYCLES]
    contexts = {cid(c): build_feature_context(c['imu_acc'], c['acc_mag'], c['att']) for c in cycles}
    return {cid(c): c for c in cycles}, contexts


# ============================== F1 ==============================

def f1_soft_vs_firm(cycles, contexts):
    """Contraste log_37_c1 (agua suave) vs log_37_c2 (agua firme), feature
    de impacto sobreposta, alinhadas no touchdown_ref. Limiares POR CICLO
    (calibrados no proprio voo de cada um, ver Tarefa 2/RELATORIO)."""
    sep_rows = _read_csv('feature_separability.csv')
    thr = {}
    for r in sep_rows:
        if r['feature'] == 'acc_dev_from_g_max_w0.5' and r['regime'] == 'voo':
            thr[(r['log_id'], r['cycle'])] = float(r['threshold_candidato'])

    fig, ax = plt.subplots(figsize=(9, 5))
    for cyc_key, color, label in [('log_37_c1', RED, 'log_37_c1 (agua suave)'),
                                   ('log_37_c2', BLUE, 'log_37_c2 (agua firme)')]:
        c = cycles[cyc_key]
        t_ref = c['old_peak_ref_t']
        series = FEATURES['acc_dev_from_g_max']['compute'](contexts[cyc_key], 0.5)
        ts = [t - t_ref for t, v in series if t_ref - 3 <= t <= t_ref + 3]
        vs = [v for t, v in series if t_ref - 3 <= t <= t_ref + 3]
        ax.plot(ts, vs, color=color, lw=1.3, label=label)
        log_id, cyc = cyc_key.split('_', 1)[0] + '_37', cyc_key.split('_')[-1]
        th = thr.get(('log_37', cyc))
        if th is not None:
            ax.axhline(th, color=color, ls='--', lw=1.0, alpha=0.6,
                       label=f'limiar por-ciclo {cyc} = {th:.2f}')

    ax.axvline(0.0, color=DARK, ls=':', lw=1.2, label='touchdown_ref (t=0)')
    ax.set_yscale('log')
    ax.set_xlabel('t - touchdown_ref  [s]')
    ax.set_ylabel('acc_dev_from_g_max  [m/s^2]  (escala log)')
    ax.set_title('F1 -- Contraste agua suave vs firme: o pico existe nos dois,\n'
                 'mas so se separa do proprio ruido de voo em c2')
    ax.text(0.02, 0.02, 'c1: pico real presente (nao "sem pico"), mas fica ABAIXO do\n'
                        'limiar calibrado no proprio voo de c1 -- voo mais ruidoso que o toque.\n'
                        'c2: pico limpo, acima do limiar calibrado no proprio voo de c2.',
           transform=ax.transAxes, fontsize=7.5, va='bottom', color='#444',
           bbox=dict(boxstyle='round', fc='white', ec='#ccc', alpha=0.9))
    ax.legend(fontsize=7.5, loc='upper right')
    fig.tight_layout()
    fig.savefig(os.path.join(FIGS_DIR, 'F1_contraste_suave_firme.pdf'))
    plt.close(fig)


# ============================== F2 ==============================

def f2_timeline_por_ciclo(cycles, contexts):
    for cyc_key, c in cycles.items():
        t_ref = c['old_peak_ref_t']
        if t_ref is None:
            continue
        t0, t1 = t_ref - 5, min(c['t_end'], t_ref + 8)

        fig, axes = plt.subplots(5, 1, sharex=True, figsize=(9, 12))
        ax_alt, ax_feat, ax_var, ax_u, ax_att = axes

        crt = [(t - t_ref, v) for t, v in c['climb_rate'] if t0 <= t <= t1]
        if crt:
            ax_alt.plot([t for t, v in crt], [v for t, v in crt], color=BLUE, lw=1.1, label='CTUN.CRt')
        ax_alt.axhline(0, color='#999', lw=0.8)
        ax_alt.set_ylabel('climb rate [m/s]')
        ax_alt.legend(fontsize=7, loc='upper right')

        feat = FEATURES['acc_dev_from_g_max']['compute'](contexts[cyc_key], 0.5)
        feat_w = [(t - t_ref, v) for t, v in feat if t0 <= t <= t1]
        if feat_w:
            ax_feat.plot([t for t, v in feat_w], [v for t, v in feat_w], color=RED, lw=1.1,
                        label='acc_dev_from_g_max (w=0.5s)')
        ax_feat.set_yscale('log')
        ax_feat.set_ylabel('feature impacto')
        ax_feat.legend(fontsize=7, loc='upper right')

        var_series = FEATURES['var_acc_mag']['compute'](contexts[cyc_key], 0.5)
        var_w = [(t - t_ref, v) for t, v in var_series if t0 <= t <= t1]
        if var_w:
            ax_var.plot([t for t, v in var_w], [v for t, v in var_w], color=ORANGE, lw=1.1, label='var(|Acc|)')
        ax_var.axhline(0.20, color=DARK, ls='--', lw=1.0, label='tau_sigma SITL = 0.20')
        ax_var.set_yscale('log')
        ax_var.set_ylabel('var(az)-like')
        ax_var.legend(fontsize=7, loc='upper right')

        motor_w = [(t - t_ref, m) for t, m in c['motor_mean'] if t0 <= t <= t1]
        if motor_w:
            ax_u.plot([t for t, m in motor_w], [m for t, m in motor_w], color=GREEN, lw=1.1, label='u_mean')
        ax_u.axhline(MOTOR_TAU_U, color=DARK, ls='--', lw=1.0, label=f'tau_u = {MOTOR_TAU_U}')
        ax_u.set_ylabel('u_mean')
        ax_u.legend(fontsize=7, loc='upper right')

        att_w = [(t - t_ref, abs(r), abs(p)) for t, r, p, y in c['att'] if t0 <= t <= t1]
        if att_w:
            ax_att.plot([t for t, r, p in att_w], [r for t, r, p in att_w], color=BLUE, lw=1.0, label='|roll|')
            ax_att.plot([t for t, r, p in att_w], [p for t, r, p in att_w], color=PURPLE, lw=1.0, label='|pitch|')
        ax_att.axhline(15.0, color=DARK, ls='--', lw=1.0, label='banda B3 = 15deg')
        ax_att.set_ylabel('graus')
        ax_att.set_xlabel('t - touchdown_ref  [s]')
        ax_att.legend(fontsize=7, loc='upper right')

        for ax in axes:
            ax.axvline(0.0, color=DARK, ls=':', lw=1.1)
            t_disarm_rel = c['t_disarm'] - t_ref
            ax.axvline(t_disarm_rel, color='#999', ls='-.', lw=1.0)

        axes[0].set_title(f'F2 -- {cyc_key} ({c["surface"]}): linha do tempo consolidada')
        fig.tight_layout()
        fig.savefig(os.path.join(FIGS_DIR, f'F2_timeline_{cyc_key}.pdf'))
        plt.close(fig)


# ============================== F3 ==============================

def f3_separabilidade(cycles, contexts):
    def regimes_for(feature_name, w):
        voo_pool, pos_pool = [], []
        for cyc_key, c in cycles.items():
            t_ref = c['ref']['t_ref']
            if t_ref is None:
                continue
            series = FEATURES[feature_name]['compute'](contexts[cyc_key], w)
            voo = [v for t, v in series if c['t_arm'] + 2.0 <= t <= t_ref - 1.0]
            pos = [v for t, v in series if t_ref <= t <= c['t_end']]
            voo_pool.extend(voo)
            pos_pool.extend(pos)
        return voo_pool, pos_pool

    var_voo, var_pos = regimes_for('var_acc_mag', 0.5)
    feat_voo, feat_pos = regimes_for('acc_dev_from_g_max', 0.5)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10, 5))
    for ax, (voo, pos), title in [(ax1, (var_voo, var_pos), 'var(|Acc|), w=0.5s\n(reprovado, Tarefa Teste Inicial)'),
                                   (ax2, (feat_voo, feat_pos), 'acc_dev_from_g_max, w=0.5s\n(feature redesenhada)')]:
        bp = ax.boxplot([voo, pos], tick_labels=['voo', 'pos_toque'], showfliers=True,
                        patch_artist=True)
        for patch, color in zip(bp['boxes'], [BLUE, RED]):
            patch.set_facecolor(color)
            patch.set_alpha(0.35)
        ax.set_yscale('log')
        ax.set_title(title, fontsize=9)
        ax.set_ylabel('valor (escala log)')
    fig.suptitle('F3 -- Separabilidade voo vs pos-toque (todos os ciclos agrupados)')
    fig.tight_layout()
    fig.savefig(os.path.join(FIGS_DIR, 'F3_separabilidade.pdf'))
    plt.close(fig)


# ============================== F4 ==============================

def f4_envelope_energia():
    rows = _read_csv('sim_energia.csv')
    synth = [r for r in rows if r['sintetico'] == 'True']
    real = [r for r in rows if r['sintetico'] == 'False']

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(8, 6))
    xs = [float(r['amplitude_pico_sintetica']) for r in synth]
    fired = [1 if r['disparou'] == 'True' else 0 for r in synth]
    ax1.plot(xs, fired, color=BLUE, marker='o', ms=3, lw=1.1, label='disparou (SINTETICO)')
    ax1.set_ylabel('disparou (0/1)')
    ax1.set_ylim(-0.15, 1.15)
    ax1.set_title('F4 -- Envelope de energia de toque (SINTETICO: superficie de resposta\n'
                 'do algoritmo sobre molde real, nao fisica de campo)')

    lat_xs = [float(r['amplitude_pico_sintetica']) for r in synth if r['latencia_s']]
    lat_ys = [float(r['latencia_s']) for r in synth if r['latencia_s']]
    ax2.plot(lat_xs, lat_ys, color=BLUE, marker='o', ms=3, lw=1.1, label='latencia (SINTETICO)')
    ax2.set_ylabel('latencia [s]')
    ax2.set_xlabel('pico de |Acc|-g sintetico  [m/s^2]')

    for r in real:
        color = RED if r['ciclo_ancora'] == 'log_37_c1' else GREEN
        x = float(r['amplitude_pico_sintetica'])
        for ax in (ax1, ax2):
            ax.axvline(x, color=color, ls='--', lw=1.2, alpha=0.8)
        ax1.text(x, 1.05, r['ciclo_ancora'], color=color, fontsize=7, ha='center')

    ax1.legend(fontsize=7, loc='lower right')
    fig.tight_layout()
    fig.savefig(os.path.join(FIGS_DIR, 'F4_envelope_energia.pdf'))
    plt.close(fig)


# ============================== F4b ==============================

def f4b_envelope_snr():
    """Reeixa F4 em RELACAO SINAL-RUIDO (fecha o achado de 2026-08-04: o
    eixo de energia ABSOLUTA da F4 original mistura o piso de ruido de c1
    com o de c2, fazendo c1 parecer que "deveria disparar" quando na
    verdade falha contra o proprio limiar calibrado no proprio voo -- ver
    RELATORIO_FUNCIONAMENTO.md Secao 1 item 2).

    piso = P99 do voo INTEIRO de cada ciclo, o MESMO estimador de Tarefa 2
    (threshold_candidato, feature_separability.csv) -- NAO o P95 causal de
    Tarefa 1 (LIMIAR_ADAPTATIVO.md): testado explicitamente e o P95 NAO
    reproduz a assimetria correta aqui, porque o unico transiente que
    desqualifica c1 (~41 m/s^2 no meio do voo) e raro o suficiente
    (~1% das amostras) para nao mover o percentil 95, mas move o 99 --
    que e o que de fato determinou fires_at_touchdown=False para c1 em
    feature_separability.csv. Decisao tomada com o usuario em 2026-08-04
    (ver LIMIAR_ADAPTATIVO.md e historico da sessao)."""
    rows = _read_csv('sim_energia.csv')
    synth = [r for r in rows if r['sintetico'] == 'True']
    real = [r for r in rows if r['sintetico'] == 'False']

    sep_rows = _read_csv('feature_separability.csv')
    piso = {}
    for r in sep_rows:
        if r['feature'] == 'acc_dev_from_g_max_w0.5' and r['regime'] == 'voo':
            piso[(r['log_id'], r['cycle'])] = float(r['threshold_candidato'])
    piso_c2 = piso[('log_37', 'c2')]

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(8, 6))
    xs = [float(r['amplitude_pico_sintetica']) / piso_c2 for r in synth]
    fired = [1 if r['disparou'] == 'True' else 0 for r in synth]
    ax1.plot(xs, fired, color=BLUE, marker='o', ms=3, lw=1.1, label='disparou (SINTETICO)')
    ax1.axvline(1.0, color=DARK, ls='--', lw=1.2, label='limiar de deteccao (SNR=1.0, por construcao)')
    ax1.set_ylabel('disparou (0/1)')
    ax1.set_ylim(-0.15, 1.15)
    ax1.set_title('F4b -- Envelope de energia de toque em RELACAO SINAL-RUIDO\n'
                 '(SINTETICO: superficie de resposta do algoritmo, nao fisica de campo;\n'
                 'supersede F4 -- ver ressalva de piso na docstring)')

    lat_xs = [float(r['amplitude_pico_sintetica']) / piso_c2 for r in synth if r['latencia_s']]
    lat_ys = [float(r['latencia_s']) for r in synth if r['latencia_s']]
    ax2.plot(lat_xs, lat_ys, color=BLUE, marker='o', ms=3, lw=1.1)
    ax2.axvline(1.0, color=DARK, ls='--', lw=1.2)
    ax2.set_ylabel('latencia [s]')
    ax2.set_xlabel('SNR = pico do toque / piso de ruido de voo do PROPRIO ciclo '
                   '(P99, feature_separability.csv)')

    for r in real:
        cyc = r['ciclo_ancora']
        parts = cyc.split('_')
        log_id, cycle = f'{parts[0]}_{parts[1]}', parts[2]
        piso_own = piso[(log_id, cycle)]
        snr_own = float(r['amplitude_pico_sintetica']) / piso_own
        color = RED if cyc == 'log_37_c1' else GREEN
        for ax in (ax1, ax2):
            ax.axvline(snr_own, color=color, ls=':', lw=1.4, alpha=0.9)
        ax1.text(snr_own, 1.05, f'{cyc}\n(limiar proprio)', color=color, fontsize=7, ha='center')

    ax1.text(0.02, 0.02,
             'Piso = P99 do voo INTEIRO de cada ciclo (Tarefa 2), nao o P95 causal\n'
             '(Tarefa 1) -- P95 nao capta o unico transiente raro (~1%) que\n'
             'desqualifica c1; P99 sim, e foi o que de fato determinou\n'
             'fires_at_touchdown=False para c1.',
             transform=ax1.transAxes, fontsize=6.5, va='bottom', color='#444',
             bbox=dict(boxstyle='round', fc='white', ec='#ccc', alpha=0.9))
    ax1.legend(fontsize=7, loc='center right')
    fig.tight_layout()
    fig.savefig(os.path.join(FIGS_DIR, 'F4b_envelope_snr.pdf'))
    plt.close(fig)


# ============================== F5 ==============================

def f5_envelope_estado_mar():
    rows = _read_csv('sim_estado_mar.csv')
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.5), sharey=True)
    colors = {'log_37_c2': RED, 'log_38_c1': GREEN}
    for ax, ciclo in zip(axes, ('log_37_c2', 'log_38_c1')):
        rs = [r for r in rows if r['ciclo_base'] == ciclo and r['detector'] == 'impact_A']
        rs.sort(key=lambda r: float(r['amplitude_graus']))
        xs = [float(r['amplitude_graus']) for r in rs]
        ys = [float(r['taxa_fp']) for r in rs]
        ax.plot(xs, ys, color=colors[ciclo], marker='o', ms=4, lw=1.2)
        ax.set_title(f'{ciclo}', fontsize=9)
        ax.set_xlabel('amplitude de onda sintetica [graus]')
        ax.set_ylim(-0.1, 1.1)
    axes[0].set_ylabel('taxa de falso positivo (Etapa A)')
    fig.suptitle('F5 -- Envelope de estado de mar (SINTETICO): onde a Etapa A comeca\n'
                'a disparar falso positivo com agitacao pos-toque')
    fig.tight_layout()
    fig.savefig(os.path.join(FIGS_DIR, 'F5_envelope_estado_mar.pdf'))
    plt.close(fig)


# ============================== F6 ==============================

def f6_criterios_assentamento(cycles):
    rows = _read_csv('settle_criteria.csv')
    cycles_order = ['log_37_c1', 'log_37_c2', 'log_37_c3', 'log_38_c1']
    criterios = ['B1_MOTOR', 'B2_LDET_NATIVO', 'B3_ATITUDE_EM_BANDA']
    colors = {'B1_MOTOR': BLUE, 'B2_LDET_NATIVO': ORANGE, 'B3_ATITUDE_EM_BANDA': RED}

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.5))
    width = 0.25
    for i, crit in enumerate(criterios):
        lats, labels = [], []
        for cyc in cycles_order:
            match = [r for r in rows if r['ciclo'] == cyc and r['criterio'] == crit
                    and r['t_settle_s'] == '1.0'
                    and (crit != 'B3_ATITUDE_EM_BANDA' or r['banda_atitude_deg'] == '15.0')]
            r = match[0] if match else None
            lats.append(float(r['latencia_s']) if (r and r['latencia_s']) else 0.0)
            labels.append(cyc)
        xs = [j + i * width for j in range(len(cycles_order))]
        bars = ax1.bar(xs, lats, width=width, color=colors[crit], label=crit, alpha=0.85)
        for j, cyc in enumerate(cycles_order):
            match = [r for r in rows if r['ciclo'] == cyc and r['criterio'] == crit
                    and r['t_settle_s'] == '1.0'
                    and (crit != 'B3_ATITUDE_EM_BANDA' or r['banda_atitude_deg'] == '15.0')]
            if match and not match[0]['t_confirma']:
                ax1.text(j + i * width, 0.05, 'NUNCA', rotation=90, fontsize=6, ha='center', color=colors[crit])
    ax1.set_xticks([j + width for j in range(len(cycles_order))])
    ax1.set_xticklabels(cycles_order, fontsize=7, rotation=15)
    ax1.set_ylabel('latencia de confirmacao [s]  (T_settle_s=1.0, B3 banda=15deg)')
    ax1.legend(fontsize=7)
    ax1.set_title('B1 vs B2 vs B3 por ciclo', fontsize=9)

    c = cycles['log_37_c2']
    t_ref = c['old_peak_ref_t']
    att_cycle = sorted((t, r, p, y) for t, r, p, y in c['att'] if t_ref - 2 <= t <= c['t_end'])
    amp = _oscillation_amplitude_causal(att_cycle, 1.0)
    b3_t, _ = b3_atitude_em_banda(c['att'], c['motor_mean'], t_ref, c['t_end'], MOTOR_TAU_U, 15.0, 0.5)
    ax2.plot([t - t_ref for t, ar, ap in amp], [ar for t, ar, ap in amp], color=BLUE, lw=1.0, label='amp. roll (1s)')
    ax2.plot([t - t_ref for t, ar, ap in amp], [ap for t, ar, ap in amp], color=PURPLE, lw=1.0, label='amp. pitch (1s)')
    ax2.axhline(15.0, color=DARK, ls='--', lw=1.0, label='banda B3 = 15deg')
    ax2.axvline(0, color=DARK, ls=':', lw=1.0, label='touchdown_ref')
    if b3_t is not None:
        ax2.axvline(b3_t - t_ref, color=RED, ls='-.', lw=1.2, label='B3 confirma')
    ax2.set_xlabel('t - touchdown_ref [s]')
    ax2.set_ylabel('amplitude oscilacao [graus]')
    ax2.legend(fontsize=7)
    ax2.set_title('log_37_c2: oscilacao de atitude e confirmacao B3', fontsize=9)

    fig.suptitle('F6 -- Criterios de confirmacao de assentamento')
    fig.tight_layout()
    fig.savefig(os.path.join(FIGS_DIR, 'F6_criterios_assentamento.pdf'))
    plt.close(fig)


# ============================== F7 ==============================

def f7_sensibilidade_janela():
    rows = _read_csv('window_sensitivity.csv')
    fig, ax = plt.subplots(figsize=(8, 4.5))
    cycles_order = [r['log_id'] for r in rows]
    x = list(range(len(rows)))
    width = 0.35
    lat_samples = [float(r['latency_samples_win_s']) if r['latency_samples_win_s'] else None for r in rows]
    lat_seconds = [float(r['latency_seconds_win_s']) if r['latency_seconds_win_s'] else None for r in rows]
    ax.bar([i - width / 2 for i in x], [v if v is not None else 0 for v in lat_samples],
          width=width, color=BLUE, label='janela de 40 amostras (fixa)')
    ax.bar([i + width / 2 for i in x], [v if v is not None else 0 for v in lat_seconds],
          width=width, color=RED, label='janela de 0.8s (taxa real)')
    for i, r in enumerate(rows):
        if r['delta_s']:
            ax.text(i, max(lat_samples[i] or 0, lat_seconds[i] or 0) + 0.15,
                   f"delta={float(r['delta_s']):.2f}s", ha='center', fontsize=7)
        elif lat_samples[i] is None:
            ax.text(i, 0.1, 'nunca c/ 40am.', ha='center', fontsize=6, rotation=90, color=BLUE)
    ax.set_xticks(x)
    ax.set_xticklabels(cycles_order, fontsize=8)
    ax.set_ylabel('latencia [s]')
    ax.set_title('F7 -- Sensibilidade de janela: amostras fixas (50Hz nominal) vs\n'
                'segundos convertidos pela taxa real (25Hz medido)')
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(FIGS_DIR, 'F7_sensibilidade_janela.pdf'))
    plt.close(fig)


def main():
    cycles, contexts = _load_cycles()
    f1_soft_vs_firm(cycles, contexts)
    print('F1 -> F1_contraste_suave_firme.pdf')
    f2_timeline_por_ciclo(cycles, contexts)
    print('F2 -> F2_timeline_<ciclo>.pdf (4 arquivos)')
    f3_separabilidade(cycles, contexts)
    print('F3 -> F3_separabilidade.pdf')
    f4_envelope_energia()
    print('F4 -> F4_envelope_energia.pdf (superseded por F4b, ver indice de figuras)')
    f4b_envelope_snr()
    print('F4b -> F4b_envelope_snr.pdf')
    f5_envelope_estado_mar()
    print('F5 -> F5_envelope_estado_mar.pdf')
    f6_criterios_assentamento(cycles)
    print('F6 -> F6_criterios_assentamento.pdf')
    f7_sensibilidade_janela()
    print('F7 -> F7_sensibilidade_janela.pdf')
    print(f'\nTodas as figuras em {FIGS_DIR}')


if __name__ == '__main__':
    main()
