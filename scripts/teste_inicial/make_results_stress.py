#!/usr/bin/env python3
"""Stress test por perturbacao dos sinais reais -- SIMULACAO SINTETICA.

MARCADO COMO SINTETICO em todo lugar (CSV, figura, texto): isso e
SUPERFICIE DE RESPOSTA DO ALGORITMO sobre um molde derivado de dado real,
NAO fisica de campo. O envelope real (onde o detector de fato funciona em
agua de verdade) so se confirma na fase de agua controlada. Nenhuma linha
aqui e reportada como medicao fisica.

Sim A (energia de toque): pega o transiente de impacto REAL de log_37_c2
(agua firme) como molde -- baseline (media pre-transiente) + transiente
(desvio da baseline) em funcao do tempo relativo ao touchdown_ref. Escala o
transiente por um fator de energia k (0.0 = achatado, ~1.5 = 1.5x o
transiente real de c2) e roda a Etapa A (acc_dev_from_g_max, causal, janela
em segundos) sobre o sinal sintetico resultante, contra um LIMIAR FIXO
(percentil 99 do voo de log_37_c2, o mesmo molde). Ancora log_37_c1 (real,
suave) e log_37_c2 (real, firme, o proprio molde -- cai em k=1.0 por
construcao) na curva pela razao entre o pico real de cada um e o pico do
molde (c2), e reavalia se cada ancora dispara contra esse MESMO limiar fixo.

Ressalva importante, achado ao rodar: por esse limiar fixo (emprestado de
c2), log_37_c1 DISPARA (pico real 7.84 m/s^2 > pico real de c2, 4.61 m/s^2
-- log_37_c1 nao tem um transiente de impacto fisicamente menor). Isso NAO
contradiz a Tarefa 2, que testou um limiar CALIBRADO NO PROPRIO VOO de cada
ciclo (mais realista operacionalmente: um detector implantado se calibraria
contra o ruido do proprio veiculo/missao, nao emprestaria limiar de outro
voo). O limiar por-ciclo de log_37_c1 saiu em 31.4 -- bem acima do seu
proprio pico de toque -- porque o VOO de c1 teve manobras maiores que o
proprio toque, nao porque o toque em si fosse fraco. Mecanismo refinado
(substitui a leitura anterior de "transicao suave nao gera pico"): o toque
de c1 gera pico inercial real e nao pequeno, mas o RUIDO DE VOO de c1
excede esse pico, entao nenhum limiar calibrado no proprio voo de c1
consegue separar os dois -- falha por confusao com voo, nao por ausencia de
sinal. A curva de energia sintetica abaixo mapeia a resposta do detector a
UM limiar fixo (o piso de deteccao em energia absoluta); a Tarefa 2 mediu a
resposta a limiares calibrados por ciclo (a separabilidade relativa ao
proprio voo). As duas leituras sao validas e respondem perguntas diferentes
-- ver RELATORIO_FUNCIONAMENTO.md.

Sim B (estado de mar): injeta oscilacao tipo onda (senoide numa frequencia
fixa dentro da faixa 0.2-1.0 Hz + ruido estocastico limitado em banda) na
atitude (roll/pitch) e um perturbacao proporcional em az, sobre o trecho
JA POS-TOQUE de um ciclo real (nao gera toque novo, so agitacao pos-toque).
Mede se isso confunde a Etapa A (falso positivo = dispara sem toque novo)
e os criterios de assentamento B1/B3 (B2 nao e simulavel aqui: e logica
interna do firmware, so temos a SAIDA do LDET.Count no log real, nao o
algoritmo para recalcular sobre sinal sintetico -- omitido do CSV, nao
inventado).
"""
import csv
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from impact_features import acc_deviation_from_g, causal_rolling_stat
from make_results_impact import CYCLES, MOTOR_TAU_U, RESULTS_DIR, cid, load_cycle
from settle_criteria import b1_motor, b3_atitude_em_banda

RNG_SEED = 20260803  # fixo p/ reprodutibilidade da componente estocastica sintetica
G = 9.80665

# ---------------- Sim A: energia de toque ----------------

TEMPLATE_LOG = 'log_37_c2'
TEMPLATE_PRE_S = 1.0      # janela antes do touchdown_ref usada p/ molde
TEMPLATE_POST_S = 2.5
BASELINE_WINDOW_S = 0.3   # trecho quieto imediatamente antes do transiente, p/ media de baseline
FEATURE_W_S = 0.5         # janela causal da Etapa A (mesma usada nas figuras da Tarefa 4)
ENERGY_LEVELS = [round(0.1 * i, 2) for i in range(0, 16)]  # 0.0 .. 1.5, 16 niveis


def _build_template(cycles_by_id):
    c = cycles_by_id[TEMPLATE_LOG]
    t_ref = c['old_peak_ref_t']
    window = sorted((t, ax, ay, az) for t, ax, ay, az in c['imu_acc']
                     if t_ref - TEMPLATE_PRE_S <= t <= t_ref + TEMPLATE_POST_S)
    baseline_pts = [(ax, ay, az) for t, ax, ay, az in window if t <= t_ref - TEMPLATE_PRE_S + BASELINE_WINDOW_S]
    bx = sum(p[0] for p in baseline_pts) / len(baseline_pts)
    by = sum(p[1] for p in baseline_pts) / len(baseline_pts)
    bz = sum(p[2] for p in baseline_pts) / len(baseline_pts)
    transient = [(t - t_ref, ax - bx, ay - by, az - bz) for t, ax, ay, az in window]
    return (bx, by, bz), transient, t_ref


def _synthesize(baseline, transient, k):
    bx, by, bz = baseline
    return [(t_rel, bx + k * dax, by + k * day, bz + k * daz)
            for t_rel, dax, day, daz in transient]


def _detect_on_series(synth_acc, threshold, w_s=FEATURE_W_S):
    acc_mag = [(t, math.sqrt(ax * ax + ay * ay + az * az)) for t, ax, ay, az in synth_acc]
    dev = acc_deviation_from_g(acc_mag)
    series = causal_rolling_stat(dev, w_s, 'max')
    for t, v in series:
        if v > threshold:
            return True, t
    return False, None


def sim_energia(cycles_by_id):
    baseline, transient, t_ref_template = _build_template(cycles_by_id)

    # limiar operacional: percentil 99 de voo de log_37_c2 (mesmo criterio
    # de calibracao usado na Tarefa 2), ja calculado em feature_separability.csv
    threshold = None
    with open(os.path.join(RESULTS_DIR, 'feature_separability.csv')) as f:
        for row in csv.DictReader(f):
            if (row['log_id'] == 'log_37' and row['cycle'] == 'c2'
                    and row['feature'] == f'acc_dev_from_g_max_w{FEATURE_W_S}'
                    and row['regime'] == 'voo'):
                threshold = float(row['threshold_candidato'])
                break
    if threshold is None:
        raise RuntimeError('threshold_candidato nao encontrado em feature_separability.csv '
                           '-- rode make_results_impact.py primeiro')

    # pico real (|acc|-g) de cada ciclo numa janela ao redor do proprio
    # touchdown_ref, p/ ancorar c1 e c2 reais na curva pela razao ao molde
    peaks = {}
    for cyc_id, c in cycles_by_id.items():
        t_ref = c['old_peak_ref_t']
        if t_ref is None:
            continue
        acc_mag = [(t, a) for t, a in c['acc_mag'] if t_ref - TEMPLATE_PRE_S <= t <= t_ref + TEMPLATE_POST_S]
        dev = acc_deviation_from_g(acc_mag)
        peaks[cyc_id] = max(v for _, v in dev) if dev else None
    peak_template = peaks[TEMPLATE_LOG]

    rows = []
    for k in ENERGY_LEVELS:
        synth = _synthesize(baseline, transient, k)
        disparou, t_disparo = _detect_on_series(synth, threshold)
        peak_synth = max(math.sqrt(ax * ax + ay * ay + az * az) - G for _, ax, ay, az in synth)
        rows.append({
            'sintetico': True, 'nivel_energia': k,
            'amplitude_pico_sintetica': peak_synth,
            'disparou': disparou, 'latencia_s': t_disparo,
            'eh_ancora_real': False, 'ciclo_ancora': '',
        })

    for cyc_id in ('log_37_c1', 'log_37_c2'):
        c = cycles_by_id[cyc_id]
        t_ref = c['old_peak_ref_t']
        real_peak = peaks.get(cyc_id)
        k_equiv = (real_peak / peak_template) if (real_peak is not None and peak_template) else None
        # dispara contra o MESMO limiar fixo usado na varredura sintetica
        # (nao o limiar por-ciclo da Tarefa 2, que e diferente por
        # construcao -- ver achado no relatorio: por esse limiar fixo,
        # log_37_c1 pode disparar mesmo tendo sido reprovado na Tarefa 2,
        # porque la o limiar era calibrado no proprio voo de c1, bem mais
        # alto que o de c2)
        real_window = [(t - t_ref, ax, ay, az) for t, ax, ay, az in c['imu_acc']
                       if t_ref - TEMPLATE_PRE_S <= t <= t_ref + TEMPLATE_POST_S]
        fired_real, t_fire_real = _detect_on_series(real_window, threshold)
        rows.append({
            'sintetico': False, 'nivel_energia': k_equiv,
            'amplitude_pico_sintetica': real_peak,
            'disparou': fired_real, 'latencia_s': t_fire_real,
            'eh_ancora_real': True, 'ciclo_ancora': cyc_id,
        })

    return rows, threshold


def write_sim_energia_csv(rows):
    path = os.path.join(RESULTS_DIR, 'sim_energia.csv')
    header = ['sintetico', 'nivel_energia', 'amplitude_pico_sintetica', 'disparou',
              'latencia_s', 'eh_ancora_real', 'ciclo_ancora']
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=header)
        w.writeheader()
        for r in rows:
            w.writerow(r)
    return path


# ---------------- Sim B: estado de mar ----------------

WAVE_FREQ_HZ = 0.5   # frequencia representativa fixa dentro de 0.2-1.0 Hz (ver docstring/relatorio)
WAVE_AMP_LEVELS_DEG = [round(2.0 * i, 1) for i in range(0, 12)]  # 0, 2, 4, ..., 22 graus
WAVE_BASE_CYCLES = ['log_37_c2', 'log_38_c1']  # agua e contraste de solo
POST_TOUCH_WINDOW_S = 6.0
STOCH_STD_FRACTION = 0.15  # ruido estocastico = fracao da amplitude senoidal


def _wave_signal(ts, amplitude_deg, freq_hz, rng):
    return [amplitude_deg * math.sin(2 * math.pi * freq_hz * t)
            + rng.gauss(0.0, amplitude_deg * STOCH_STD_FRACTION) for t in ts]


def sim_estado_mar(cycles_by_id, threshold_impact):
    rows = []
    for cyc_key in WAVE_BASE_CYCLES:
        c = cycles_by_id[cyc_key]
        t_ref = c['old_peak_ref_t']
        if t_ref is None:
            continue
        t_end = min(c['t_end'], t_ref + POST_TOUCH_WINDOW_S)
        att_post = sorted((t, r, p, y) for t, r, p, y in c['att'] if t_ref <= t <= t_end)
        acc_post = sorted((t, ax, ay, az) for t, ax, ay, az in c['imu_acc'] if t_ref <= t <= t_end)
        motor_post = sorted((t, m) for t, m in c['motor_mean'] if t_ref <= t <= t_end)
        if not att_post or not acc_post:
            continue

        for amp in WAVE_AMP_LEVELS_DEG:
            rng = random.Random(RNG_SEED + int(amp * 10))
            ts_att = [t for t, r, p, y in att_post]
            wave_roll = _wave_signal(ts_att, amp, WAVE_FREQ_HZ, rng)
            wave_pitch = _wave_signal(ts_att, amp, WAVE_FREQ_HZ, random.Random(RNG_SEED + 1000 + int(amp * 10)))
            synth_att = [(t, r + wr, p + wp, y) for (t, r, p, y), wr, wp in
                         zip(att_post, wave_roll, wave_pitch)]

            # perturbacao proporcional em az: mesma amplitude normalizada
            # (grau->m/s^2 por uma escala fixa arbitraria, documentada) aplicada
            # a |Acc| via az, para a Etapa A ver agitacao tambem na aceleracao
            ACCEL_PER_DEG = 0.15  # escala sintetica: 1 grau de onda ~ 0.15 m/s^2 de agitacao vertical
            ts_acc = [t for t, ax, ay, az in acc_post]
            wave_az = _wave_signal(ts_acc, amp * ACCEL_PER_DEG, WAVE_FREQ_HZ,
                                    random.Random(RNG_SEED + 2000 + int(amp * 10)))
            synth_acc = [(t, ax, ay, az + wz) for (t, ax, ay, az), wz in zip(acc_post, wave_az)]

            # Etapa A: falso positivo = dispara em cima do trecho JA pos-toque
            fired, t_fire = _detect_on_series(
                [(t - t_ref, ax, ay, az) for t, ax, ay, az in synth_acc], threshold_impact)
            rows.append({'sintetico': True, 'nivel_onda': WAVE_AMP_LEVELS_DEG.index(amp),
                         'amplitude_graus': amp, 'freq_hz': WAVE_FREQ_HZ,
                         'ciclo_base': cyc_key, 'detector': 'impact_A',
                         'taxa_fp': (1.0 if fired else 0.0),
                         'b_confirma': '', 'latencia_confirma_s': t_fire})

            # B1 (motor) -- motor nao e perturbado pela onda (nao ha sinal
            # sintetico de motor aqui), entao mede se B1 ainda confirma
            # dentro do pos-toque simulado (deve, motor real ja caiu)
            t_conf_b1 = b1_motor(motor_post, t_ref, t_end, MOTOR_TAU_U, 1.0)
            rows.append({'sintetico': True, 'nivel_onda': WAVE_AMP_LEVELS_DEG.index(amp),
                         'amplitude_graus': amp, 'freq_hz': WAVE_FREQ_HZ,
                         'ciclo_base': cyc_key, 'detector': 'B1_motor',
                         'taxa_fp': '', 'b_confirma': t_conf_b1 is not None,
                         'latencia_confirma_s': (t_conf_b1 - t_ref) if t_conf_b1 else None})

            # B3 (atitude em banda, 15deg/0.5s -- candidato recomendado) sobre a atitude perturbada
            t_conf_b3, _ = b3_atitude_em_banda(synth_att, motor_post, t_ref, t_end,
                                                MOTOR_TAU_U, 15.0, 0.5)
            rows.append({'sintetico': True, 'nivel_onda': WAVE_AMP_LEVELS_DEG.index(amp),
                         'amplitude_graus': amp, 'freq_hz': WAVE_FREQ_HZ,
                         'ciclo_base': cyc_key, 'detector': 'B3_atitude_15deg',
                         'taxa_fp': '', 'b_confirma': t_conf_b3 is not None,
                         'latencia_confirma_s': (t_conf_b3 - t_ref) if t_conf_b3 else None})
    return rows


def write_sim_estado_mar_csv(rows):
    path = os.path.join(RESULTS_DIR, 'sim_estado_mar.csv')
    header = ['sintetico', 'nivel_onda', 'amplitude_graus', 'freq_hz', 'ciclo_base',
              'detector', 'taxa_fp', 'b_confirma', 'latencia_confirma_s']
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=header)
        w.writeheader()
        for r in rows:
            w.writerow(r)
    return path


def main():
    os.makedirs(RESULTS_DIR, exist_ok=True)
    cycles = [load_cycle(c) for c in CYCLES]
    cycles_by_id = {cid(c): c for c in cycles}

    rows_a, threshold = sim_energia(cycles_by_id)
    path_a = write_sim_energia_csv(rows_a)
    print(f'sim_energia.csv: {len(rows_a)} linhas (limiar={threshold:.3f}) -> {path_a}')
    for r in rows_a:
        if r['eh_ancora_real']:
            print(f"  ancora real {r['ciclo_ancora']}: k_equiv={r['nivel_energia']} "
                 f"disparou={r['disparou']}")

    rows_b = sim_estado_mar(cycles_by_id, threshold)
    path_b = write_sim_estado_mar_csv(rows_b)
    print(f'\nsim_estado_mar.csv: {len(rows_b)} linhas -> {path_b}')

    return rows_a, rows_b, threshold


if __name__ == '__main__':
    main()
