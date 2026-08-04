#!/usr/bin/env python3
"""Verificacao pontual (fora da sequencia Tarefa 1-4): log_37_c2 disparou na
Tarefa 3 (SNR=1.34, latencia=-0.98s -- ANTES do touchdown_ref). A usuaria
levantou a hipotese de que esse disparo pegou um baque de instabilidade
PRE-toque (veiculo ainda no ar) em vez do toque na agua, e que um limiar P99
"padrao" (fora deste harness) nao reproduziu o disparo.

Este script usa o MESMO harness que gerou os numeros da Tarefa 3
(make_reteste_expandido.py: load_water_cycle, first_fire_time; make_results_impact.py:
regime_series, check_firing) -- nao reimplementa nada -- para:

  1. reportar t_fire e t_ref (harness, Tarefa 3);
  2. reportar altitude (baro) e climb_rate (CTUN.CRt) em t_fire vs t_disarme
     (proxy do nivel da agua), com a ressalva ja documentada em
     touchdown_ref_altmotor.py de que BARO.Alt deriva continuamente (nao
     confiavel como nivel absoluto) -- e reportar o sinal de MOTOR (RCOU),
     que e o mesmo tipo de sinal que a propria referencia altitude+motor usa
     para ancorar t_ref, como evidencia complementar mais confiavel aqui;
  3. plotar os ultimos ~4s do ciclo: feature + |Acc|-g cru + motor, com
     t_fire/t_ref marcados -> F10_c2_verificacao_latencia.pdf;
  4. testar robustez do limiar a P95/P99/P99.5 (janela de voo padrao da
     Tarefa 3) E a uma definicao de janela de voo MAIS AMPLA (sem excluir o
     REGIME_GAP_S de 1s antes do touchdown_ref) -- e' essa segunda variacao,
     nao a de percentil, que reproduz o resultado da checagem independente
     da usuaria (ver saida abaixo)."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.signal import find_peaks

from extract_bin_log import N_MOTORS, acc_magnitude, extract
from impact_features import FEATURES, acc_deviation_from_g, build_feature_context
from make_reteste_expandido import (REGIME_GAP_S, TOUCHDOWN_POST_MARGIN_S, W_FEATURE_S,
                                    _load_inventario_times, first_fire_time, load_water_cycle)
from make_results_impact import RESULTS_DIR, check_firing, regime_series

DOCS_DIR = os.path.join(os.path.dirname(RESULTS_DIR), '..', 'docs', 'teste_inicial')
DOCS_DIR = os.path.normpath(DOCS_DIR)
FIGS_DIR = os.path.join(RESULTS_DIR, 'figs')

LOG_ID, CICLO_IDX = 'log_37', 'c2'
DATA_LOGS_DIR = os.path.join(os.path.dirname(RESULTS_DIR), '..', 'data', 'logs')
DATA_LOGS_DIR = os.path.normpath(DATA_LOGS_DIR)

BLUE, RED, DARK, GREEN, GRAY, ORANGE = '#2b6cb0', '#c53030', '#333333', '#2f855a', '#888888', '#dd6b20'


def _pct_threshold(vals, p):
    s = sorted(vals)
    idx = min(len(s) - 1, int(round(p * (len(s) - 1))))
    return s[idx]


def _last_at(series_sorted, t):
    val = None
    for tt, v in series_sorted:
        if tt > t:
            break
        val = v
    return val


def main():
    os.makedirs(FIGS_DIR, exist_ok=True)

    t_arme, t_disarme = _load_inventario_times()[(LOG_ID, CICLO_IDX)]
    c = load_water_cycle(LOG_ID, CICLO_IDX, t_arme, t_disarme)
    t_ref = c['ref']['t_ref']

    ctx = build_feature_context(c['imu_acc'], c['acc_mag'], c['att'])
    series = FEATURES['acc_dev_from_g_max']['compute'](ctx, W_FEATURE_S)
    voo, pos = regime_series(series, t_arme, t_ref, t_disarme, c['t_end'])
    voo_vals = [v for _, v in voo]
    thr_p99 = _pct_threshold(voo_vals, 0.99)

    window_start, window_end = t_ref - REGIME_GAP_S, t_disarme + TOUCHDOWN_POST_MARGIN_S
    t_fire = first_fire_time(series, thr_p99, window_start, window_end)
    latencia = t_fire - t_ref if t_fire is not None else None
    pico_toque = max(v for t, v in series if window_start <= t <= window_end)

    print('=== 1. t_fire / t_ref (harness, Tarefa 3) ===')
    print(f'  t_arme={t_arme:.3f}s (pos-arme) t_disarme={t_disarme:.3f}s (pos-arme)')
    print(f'  t_ref (touchdown_ref_altmotor)  = {t_ref:.3f}s pos-arme (conf={c["ref"]["confidence"]}, '
         f'{c["ref"]["note"]})')
    print(f'  t_fire (disparo do detector)     = {t_fire:.3f}s pos-arme')
    print(f'  latencia t_fire - t_ref          = {latencia:+.3f}s')

    # --- 2. altitude/climb_rate/motor no instante do disparo vs desarme ---
    data = extract(os.path.join(DATA_LOGS_DIR, f'{LOG_ID}_UnknownDate.bin'), n_motors=N_MOTORS)
    baro = sorted(data['baro'])
    crt = sorted(data['climb_rate'])
    motor = sorted(data['motor_mean'])

    baro_fire, crt_fire, motor_fire = (_last_at(baro, t_fire), _last_at(crt, t_fire), _last_at(motor, t_fire))
    baro_ref, crt_ref, motor_ref = (_last_at(baro, t_ref), _last_at(crt, t_ref), _last_at(motor, t_ref))
    baro_disarm, crt_disarm, motor_disarm = (_last_at(baro, t_disarme), _last_at(crt, t_disarme),
                                             _last_at(motor, t_disarme))
    motor_peak_t, motor_peak_v = max(((t, v) for t, v in motor if t_fire <= t <= t_disarme), key=lambda x: x[1])

    print('\n=== 2. Altitude (BARO, deriva conhecida) / climb_rate (CTUN.CRt) / motor (RCOU) ===')
    print(f'  em t_fire  ({t_fire:.3f}s): baro={baro_fire:.2f}  crt={crt_fire:+.2f} m/s  motor={motor_fire:.3f}')
    print(f'  em t_ref   ({t_ref:.3f}s): baro={baro_ref:.2f}  crt={crt_ref:+.2f} m/s  motor={motor_ref:.3f}')
    print(f'  em t_disarme({t_disarme:.3f}s): baro={baro_disarm:.2f}  crt={crt_disarm:+.2f} m/s  '
         f'motor={motor_disarm:.3f}  <- proxy do nivel da agua (assentado)')
    print(f'  motor SOBE de {motor_fire:.3f} (em t_fire) ate pico de {motor_peak_v:.3f} em t={motor_peak_t:.3f}s '
         f'({motor_peak_t - t_fire:+.2f}s apos t_fire), so DEPOIS cai e sustenta ~{motor_disarm:.3f} ate o desarme.')
    print('  Leitura: BARO tem deriva continua documentada (touchdown_ref_altmotor.py) -- nao confiavel')
    print('  como nivel absoluto aqui. CRt fica dentro da propria banda de ruido nos tres instantes (sem')
    print('  descida forte detectavel). O sinal mais informativo disponivel e o MOTOR: em t_fire o motor')
    print('  esta subindo para uma RAMPA DE CORRECAO (pico ~%.2f, %.2fs depois), nao no patamar baixo e' % (
        motor_peak_v, motor_peak_t - t_fire))
    print('  constante que so se estabelece em t_ref e sustenta ate o desarme -- assinatura de veiculo')
    print('  ainda reagindo/instavel no momento do disparo, nao assentado.')

    # --- 3. figura ---
    t0, t1 = t_disarme - 4.0, min(c['t_end'], t_disarme + 2.0)
    dev_raw = acc_deviation_from_g(c['acc_mag'])
    raw_w = [(t, v) for t, v in dev_raw if t0 <= t <= t1]
    feat_w = [(t, v) for t, v in series if t0 <= t <= t1]
    motor_w = [(t, v) for t, v in motor if t0 <= t <= t1]

    ts_raw = [t for t, _ in raw_w]
    vs_raw = [v for _, v in raw_w]
    idx_pk, _ = find_peaks(vs_raw, height=1.0, distance=max(1, round(0.25 / 0.04)))
    peaks_t = [ts_raw[i] for i in idx_pk]
    peaks_v = [vs_raw[i] for i in idx_pk]

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(10, 7),
                                   gridspec_kw={'height_ratios': [3, 1.2]})
    ax1.plot(ts_raw, vs_raw, color=GRAY, lw=0.8, alpha=0.85, label='|Acc| - g (bruto)')
    ax1.scatter(peaks_t, peaks_v, s=55, facecolors='none', edgecolors=DARK, linewidths=1.1, zorder=3,
               label='picos locais no bruto (trem de baques)')
    ax1.plot([t for t, _ in feat_w], [v for _, v in feat_w], color=BLUE, lw=1.6,
            label=f'acc_dev_from_g_max (w={W_FEATURE_S}s)')
    ax1.axhline(thr_p99, color=DARK, ls='--', lw=1.2, label=f'limiar por-ciclo P99 = {thr_p99:.3f}')
    ax1.axvline(t_fire, color=RED, ls='-', lw=1.6, label=f't_fire = {t_fire:.3f}s (disparo)')
    ax1.axvline(t_ref, color=GREEN, ls=':', lw=1.8, label=f't_ref = {t_ref:.3f}s (touchdown_ref alt+motor)')
    ax1.annotate('t_fire cai num baque ISOLADO, antes da\nrampa de correcao do motor (painel de\n'
                'baixo) -- nao no patamar assentado de t_ref',
                xy=(t_fire, pico_toque), xycoords='data',
                xytext=(0.42, 0.78), textcoords='axes fraction',
                fontsize=8, color=RED, ha='left',
                arrowprops=dict(arrowstyle='->', color=RED, lw=1.2))
    ax1.set_ylabel('|Acc| - g  /  feature  [m/s^2]')
    ax1.set_title(f'F10 -- {LOG_ID}_{CICLO_IDX}: t_fire e um baque pre-toque ou o toque em si?\n'
                 'trem de baques de instabilidade perto da agua, limiar e disparo do harness (Tarefa 3)')
    ax1.legend(fontsize=7.5, loc='upper left')

    ax2.plot([t for t, _ in motor_w], [v for _, v in motor_w], color=ORANGE, lw=1.4, label='motor_mean (RCOU)')
    ax2.axvline(t_fire, color=RED, ls='-', lw=1.6)
    ax2.axvline(t_ref, color=GREEN, ls=':', lw=1.8)
    ax2.axvline(motor_peak_t, color=DARK, ls='--', lw=1.0, alpha=0.7)
    ax2.annotate(f'pico de correcao\n{motor_peak_v:.2f}', xy=(motor_peak_t, motor_peak_v),
                xytext=(8, -6), textcoords='offset points', fontsize=7.5, color=DARK)
    ax2.set_ylabel('motor_mean')
    ax2.set_xlabel('t (s pos-arme)')
    ax2.legend(fontsize=7.5, loc='upper left')

    footer = (
        f'Latencia t_fire-t_ref = {latencia:+.2f}s. BARO deriva continuamente (nao confiavel como nivel\n'
        'absoluto, ja documentado em touchdown_ref_altmotor.py); CRt fica dentro da propria banda de\n'
        f'ruido nos tres instantes. O motor SOBE logo apos t_fire ate um pico de correcao ({motor_peak_v:.2f},\n'
        f'em t+{motor_peak_t - t_fire:.2f}s) e so DEPOIS assenta no patamar baixo e constante que ancora t_ref --\n'
        'assinatura de veiculo ainda reagindo no momento do disparo, nao assentado.\n'
        '4 ciclos = 1 campanha/1 dia; de-risco offline, nao prova.'
    )
    fig.text(0.5, 0.005, footer, ha='center', va='bottom', fontsize=7, color='#444')
    fig.tight_layout(rect=(0, 0.17, 1, 0.96))
    out_path = os.path.join(FIGS_DIR, 'F10_c2_verificacao_latencia.pdf')
    fig.savefig(out_path)
    plt.close(fig)
    print(f'\n=== 3. figura -> {out_path} ===')

    # --- 4. robustez do limiar ---
    print('\n=== 4. Robustez do limiar ===')
    print('  4a. Variando so o PERCENTIL, janela de voo padrao da Tarefa 3 '
         f'(t_arme+2.0s ate t_ref-{REGIME_GAP_S}s, n={len(voo_vals)} amostras):')
    for p in (0.95, 0.99, 0.995):
        thr = _pct_threshold(voo_vals, p)
        fires, _ = check_firing(series, thr, t_ref, t_disarme, lead_s=REGIME_GAP_S)
        print(f'      P{p * 100:>5.1f}: limiar={thr:.4f}  SNR={pico_toque / thr:.3f}  dispara={fires}')
    print('      -> disparo SOBREVIVE aos 3 percentis (a janela de voo desta rodada tem so 2 valores')
    print('         distintos de patamar, entao P95/P99/P99.5 colapsam no mesmo limiar aqui).')

    voo_wide = [v for t, v in series if t_arme <= t < t_ref]
    print(f'\n  4b. Variando a DEFINICAO da janela de voo (sem excluir VOO_MIN_LEAD_S nem REGIME_GAP_S -- '
         f'toda amostra entre t_arme e t_ref, n={len(voo_wide)} amostras, o que uma checagem '
         'independente faria de forma natural):')
    for p in (0.95, 0.99, 0.995):
        thr = _pct_threshold(voo_wide, p)
        fires, _ = check_firing(series, thr, t_ref, t_disarme, lead_s=REGIME_GAP_S)
        print(f'      P{p * 100:>5.1f}: limiar={thr:.4f}  SNR={pico_toque / thr:.3f}  dispara={fires}')
    print('      -> com essa janela mais ampla e natural, o limiar EMPATA com o proprio pico_toque')
    print('         (SNR=1.000 exato) e o disparo SOME nos 3 percentis -- reproduz a checagem')
    print('         independente da usuaria. A "separacao" do c2 na Tarefa 3 depende inteiramente de')
    print('         excluir a propria janela de 1s (REGIME_GAP_S) que contem o pico que dispara --')
    print('         escolha metodologica especifica deste harness, nao uma folga de sinal-ruido real.')

    return {
        't_fire': t_fire, 't_ref': t_ref, 'latencia': latencia,
        'motor_fire': motor_fire, 'motor_peak_v': motor_peak_v, 'motor_peak_t': motor_peak_t,
        'motor_disarm': motor_disarm, 'thr_p99': thr_p99, 'pico_toque': pico_toque,
    }


if __name__ == '__main__':
    main()
