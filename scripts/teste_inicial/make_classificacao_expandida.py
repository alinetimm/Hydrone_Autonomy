#!/usr/bin/env python3
"""Tarefa 2 da expansao do dataset: classificacao agua/solo/outro dos
ciclos eh_voo_real=True de inventario_ciclos.csv (Tarefa 1), usando os
MESMOS 3 sinais qualitativos que fecharam CLASSIFICACAO_LOGS.md no Teste
Inicial original (LDET nativo, oscilacao de atitude, decaimento do
transiente de impacto) -- aqui operacionalizados em regras quantitativas
para poder rodar sem inspecao visual em qualquer numero de ciclos.

Os limiares de cada sinal (LDET_MAX_RESETS, ATT_RATIO_SOLO_MAX,
DECAY_RESIDUAL_SOLO_MAX_MS2) nao sao arbitrarios: foram fixados batendo
contra os 4 ciclos ja classificados a olho em CLASSIFICACAO_LOGS.md
(log_37_c1/c2 = agua, log_37_c3/log_38_c1 = solo) -- ver check_calibracao()
abaixo, que falha ruidosamente se a regra nao reproduzir esses 4 veredictos
conhecidos antes de aplicar a qualquer ciclo novo.

O sinal de baro (4o sinal do documento original) foi descartado aqui por
instrucao explicita da Tarefa 2 (usar so os 3 sinais) e porque o proprio
CLASSIFICACAO_LOGS.md ja o reportava como fraco/nao decisivo."""
import csv
import os
import statistics as stats
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from extract_bin_log import N_MOTORS, acc_magnitude, extract
from impact_features import acc_deviation_from_g

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DATA_LOGS_DIR = os.path.join(REPO_ROOT, 'data', 'logs')
RESULTS_DIR = os.path.join(REPO_ROOT, 'results', 'teste_inicial')
DOCS_DIR = os.path.join(REPO_ROOT, 'docs', 'teste_inicial')

ATT_PRE_WINDOW_S = 5.0          # mesma janela pre-toque de CLASSIFICACAO_LOGS.md
ATT_POST_MARGIN_S = 3.0         # pos = [t_ref, t_disarm + 3s], idem
ATT_RATIO_SOLO_MAX = 0.3        # abaixo disso, atitude "despenca" (parada rigida)
DECAY_WINDOW_START_S = 1.5      # janela [1.5, 3.0)s pos-toque, a mais discriminante
DECAY_WINDOW_END_S = 3.0        # do documento original (residuo "preso" vs decaido)
DECAY_RESIDUAL_SOLO_MAX_MS2 = 0.15
POST_DISARM_MARGIN_S = 5.0      # folga de extracao p/ janelas pos-desarme acima

# Ciclos com veredito ja estabelecido a olho em CLASSIFICACAO_LOGS.md,
# usados so para calibrar/checar as regras quantitativas acima -- NAO
# reescritos, so relidos do mesmo log fonte.
SANITY_CYCLES = [
    {'log_id': 'log_37', 'ciclo_idx': 'c1', 't_arme': 207.815075, 't_disarme': 248.215018,
     't_touchdown_ref': 247.51789, 'esperado': 'agua'},
    {'log_id': 'log_37', 'ciclo_idx': 'c2', 't_arme': 305.715033, 't_disarme': 310.61499,
     't_touchdown_ref': 309.717949, 'esperado': 'agua'},
    {'log_id': 'log_37', 'ciclo_idx': 'c3', 't_arme': 356.315071, 't_disarme': 374.714995,
     't_touchdown_ref': 373.717981, 'esperado': 'solo'},
    {'log_id': 'log_38', 'ciclo_idx': 'c1', 't_arme': 144.062346, 't_disarme': 160.36228,
     't_touchdown_ref': 158.665426, 'esperado': 'solo'},
]


def _log_path(log_id):
    return os.path.join(DATA_LOGS_DIR, f'{log_id}_UnknownDate.bin')


def _load_window(log_id, t_arme, t_disarme):
    data = extract(_log_path(log_id), n_motors=N_MOTORS)
    t_end = t_disarme + POST_DISARM_MARGIN_S
    imu_acc = [x for x in data['imu_acc'] if t_arme <= x[0] <= t_end]
    acc_mag = [x for x in acc_magnitude(data['imu_acc']) if t_arme <= x[0] <= t_end]
    att = [x for x in data['att'] if t_arme <= x[0] <= t_end]
    ldet = [x for x in data['ldet'] if t_arme <= x[0] <= t_end]
    return {'imu_acc': imu_acc, 'acc_mag': acc_mag, 'att': att, 'ldet': ldet, 't_end': t_end}


def ldet_signal(ldet, t_ref, t_disarme):
    """Conta resets (Count cai) de LDET.Count na janela [t_ref, t_disarme].
    Ramp limpa sem reset = solo (parada rigida); qualquer reset = agua
    (condicao de 'quieto' interrompida por instabilidade)."""
    window = sorted((t, c) for t, c in ldet if t_ref <= t <= t_disarme)
    if len(window) < 2:
        return 'indefinido', None
    n_resets = sum(1 for i in range(1, len(window)) if window[i][1] < window[i - 1][1])
    return ('solo' if n_resets == 0 else 'agua'), n_resets


def atitude_signal(att, t_ref, t_disarme):
    """Razao std(pos-toque)/std(pre-toque) de roll e pitch. Razao baixa nos
    dois eixos = atitude despencou (parada rigida, solo); alta ou >=1 =
    plataforma segue se movendo (agua)."""
    pre = [(t, r, p) for t, r, p, y in att if t_ref - ATT_PRE_WINDOW_S <= t < t_ref]
    post = [(t, r, p) for t, r, p, y in att if t_ref <= t <= t_disarme + ATT_POST_MARGIN_S]
    if len(pre) < 3 or len(post) < 3:
        return 'indefinido', None, None
    roll_pre = stats.pstdev([r for _, r, _ in pre])
    pitch_pre = stats.pstdev([p for _, _, p in pre])
    roll_post = stats.pstdev([r for _, r, _ in post])
    pitch_post = stats.pstdev([p for _, _, p in post])
    if roll_pre < 1e-6 or pitch_pre < 1e-6:
        return 'indefinido', None, None
    ratio_roll = roll_post / roll_pre
    ratio_pitch = pitch_post / pitch_pre
    solo = ratio_roll < ATT_RATIO_SOLO_MAX and ratio_pitch < ATT_RATIO_SOLO_MAX
    return ('solo' if solo else 'agua'), ratio_roll, ratio_pitch


def decaimento_signal(acc_mag, t_ref, t_disarme):
    """Media de |Acc|-g na janela [t_ref+1.5, t_ref+3.0)s -- residuo baixo
    (<0.15 m/s^2) = decaiu a quase zero (solo); residuo mais alto = fica
    'preso' numa banda de oscilacao amortecida (agua)."""
    dev = acc_deviation_from_g(acc_mag)
    w0, w1 = t_ref + DECAY_WINDOW_START_S, t_ref + DECAY_WINDOW_END_S
    vals = [v for t, v in dev if w0 <= t < w1]
    if len(vals) < 3:
        return 'indefinido', None
    residual = stats.mean(vals)
    return ('solo' if residual < DECAY_RESIDUAL_SOLO_MAX_MS2 else 'agua'), residual


def classify_cycle(log_id, ciclo_idx, t_arme, t_disarme, t_touchdown_ref):
    w = _load_window(log_id, t_arme, t_disarme)
    ldet_v, n_resets = ldet_signal(w['ldet'], t_touchdown_ref, t_disarme)
    att_v, ratio_roll, ratio_pitch = atitude_signal(w['att'], t_touchdown_ref, t_disarme)
    dec_v, residual = decaimento_signal(w['acc_mag'], t_touchdown_ref, t_disarme)

    sinais = [s for s in (ldet_v, att_v, dec_v) if s in ('agua', 'solo')]
    n_agua = sinais.count('agua')
    n_solo = sinais.count('solo')
    n_def = len(sinais)

    if n_def == 0:
        veredicto, confianca = 'outro', 'baixa'
    elif n_agua == n_def or n_solo == n_def:
        veredicto = 'agua' if n_agua == n_def else 'solo'
        confianca = 'alta' if n_def == 3 else 'media'
    elif n_agua != n_solo:
        veredicto = 'agua' if n_agua > n_solo else 'solo'
        confianca = 'media'
    else:
        veredicto, confianca = 'outro', 'baixa'

    return {
        'log_id': log_id, 'ciclo_idx': ciclo_idx,
        'ldet_sinal': ldet_v, 'ldet_n_resets': n_resets if n_resets is not None else '',
        'atitude_sinal': att_v,
        'atitude_ratio_roll': ratio_roll if ratio_roll is not None else '',
        'atitude_ratio_pitch': ratio_pitch if ratio_pitch is not None else '',
        'decaimento_sinal': dec_v,
        'decaimento_residual_ms2': residual if residual is not None else '',
        'veredito': veredicto, 'confianca': confianca,
    }


def check_calibracao():
    """Roda os 3 sinais nos 4 ciclos ja classificados a olho no Teste
    Inicial original e falha ruidosamente se o veredito nao bater --
    condicao de sanidade explicita da Tarefa 2 antes de classificar
    qualquer ciclo novo."""
    print('Checagem de calibracao (4 ciclos ja conhecidos, CLASSIFICACAO_LOGS.md):')
    ok = True
    rows = []
    for c in SANITY_CYCLES:
        r = classify_cycle(c['log_id'], c['ciclo_idx'], c['t_arme'], c['t_disarme'], c['t_touchdown_ref'])
        match = r['veredito'] == c['esperado']
        ok = ok and match
        status = 'OK' if match else '*** DIVERGIU ***'
        print(f"  {c['log_id']}_{c['ciclo_idx']}: esperado={c['esperado']} obtido={r['veredito']} "
              f"(conf={r['confianca']}, ldet={r['ldet_sinal']}, atitude={r['atitude_sinal']}, "
              f"decaimento={r['decaimento_sinal']}) {status}")
        rows.append(r)
    if not ok:
        print('\n*** CLASSIFICADOR REGREDIU -- nao reproduz o veredito conhecido de CLASSIFICACAO_LOGS.md. ***')
        print('*** Nao prosseguir para classificar ciclos novos sem revisar as regras. ***')
    else:
        print('\nCalibracao OK -- as 3 regras reproduzem os 4 veredictos conhecidos.')
    return ok, rows


def load_inventario_voo_real():
    path = os.path.join(RESULTS_DIR, 'inventario_ciclos.csv')
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return [r for r in rows if r['eh_voo_real'] == 'True']


def write_csv(rows):
    path = os.path.join(RESULTS_DIR, 'classificacao_ciclos.csv')
    header = ['log_id', 'ciclo_idx', 'ldet_sinal', 'ldet_n_resets', 'atitude_sinal',
              'atitude_ratio_roll', 'atitude_ratio_pitch', 'decaimento_sinal',
              'decaimento_residual_ms2', 'veredito', 'confianca']
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=header)
        w.writeheader()
        for r in rows:
            w.writerow(r)
    return path


def write_report(rows, calib_ok, calib_rows, voo_real_rows):
    lines = [
        '# Classificacao expandida agua/solo/outro (11 logs, log_30..log_40)',
        '',
        'Gerado por make_classificacao_expandida.py a partir de '
        '`results/teste_inicial/inventario_ciclos.csv` (Tarefa 1) -- so os ciclos '
        'com `eh_voo_real=True`. 3 sinais, operacionalizados a partir de '
        '`CLASSIFICACAO_LOGS.md` (Teste Inicial original): LDET nativo (resets '
        'na janela pos-toque), oscilacao de atitude (razao std pos/pre-toque, '
        'roll e pitch), decaimento do transiente de impacto (residuo medio de '
        '\\|Acc\\|-g em [1.5, 3.0)s pos-toque).',
        '',
        '## Checagem de calibracao (4 ciclos ja conhecidos)',
        '',
        '| ciclo | esperado | obtido | confianca | ldet | atitude | decaimento | status |',
        '|---|---|---|---|---|---|---|---|',
    ]
    for c, r in zip(SANITY_CYCLES, calib_rows):
        match = r['veredito'] == c['esperado']
        status = 'OK' if match else '**DIVERGIU**'
        lines.append(f"| {c['log_id']}_{c['ciclo_idx']} | {c['esperado']} | {r['veredito']} | "
                     f"{r['confianca']} | {r['ldet_sinal']} | {r['atitude_sinal']} | "
                     f"{r['decaimento_sinal']} | {status} |")
    lines.append('')
    if calib_ok:
        lines.append('Calibracao OK -- as 3 regras quantitativas reproduzem os 4 veredictos '
                     'ja estabelecidos a olho no Teste Inicial original.')
    else:
        lines.append('**CALIBRACAO FALHOU** -- pelo menos um veredito conhecido nao foi '
                     'reproduzido. Os resultados abaixo para os ciclos NOVOS sao suspeitos '
                     'ate essa divergencia ser resolvida.')
    lines.append('')

    lines.append('## Veredito por ciclo novo (voo real, log_30..log_40)')
    lines.append('')
    lines.append('| ciclo | veredito | confianca | ldet | atitude | decaimento |')
    lines.append('|---|---|---|---|---|---|')
    for r in rows:
        lines.append(f"| {r['log_id']}_{r['ciclo_idx']} | **{r['veredito']}** | {r['confianca']} | "
                     f"{r['ldet_sinal']} | {r['atitude_sinal']} | {r['decaimento_sinal']} |")
    lines.append('')

    n_agua = sum(1 for r in rows if r['veredito'] == 'agua')
    novos_agua = [r for r in rows if r['veredito'] == 'agua' and r['log_id'] != 'log_37']
    novos_agua_ids = ', '.join(f"{r['log_id']}_{r['ciclo_idx']}" for r in novos_agua)
    lines.append(f'**{n_agua} ciclo(s) classificados agua** entre os {len(rows)} ciclos de voo real '
                 f'que passam o filtro da Tarefa 1 (inclui log_37_c1, ja conhecido). Descontando '
                 f'log_37_c1, **{len(novos_agua)} veredicto(s) agua sao genuinamente novos**: '
                 f'{novos_agua_ids}.')
    lines.append('')
    lines.append('## Ressalva sobre o filtro de voo real (Tarefa 1) e a amostra classificavel aqui')
    lines.append('')
    lines.append('O filtro dur_s>=8 E excursao_baro_m>=5 (Tarefa 1) **exclui log_37_c2** '
                 '(dur=4.90s, um toque-d\'agua breve ja confirmado agua no Teste Inicial '
                 'original) e **inclui log_37_c3** (solo com casco ja molhado, nao um dos '
                 'dois ciclos de agua conhecidos). Ou seja: o conjunto de ciclos '
                 '`eh_voo_real=True` desta rodada NAO contem os dois ciclos de agua '
                 'originais juntos -- so log_37_c1. Isso significa que a checagem de '
                 'sanidade pedida ("log_37 c1/c2 tem que sair agua") so pode ser feita '
                 'reclassificando log_37_c2 manualmente fora do filtro de voo real (ver '
                 'tabela de calibracao acima, que inclui os 4 ciclos conhecidos '
                 'INDEPENDENTE do filtro da Tarefa 1) -- nao pela lista de "ciclo novo" '
                 'acima. Ver inventario_ciclos.csv para a lista completa com motivo_descarte.')

    path = os.path.join(DOCS_DIR, 'CLASSIFICACAO_LOGS_EXPANDIDA.md')
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    return path


def main():
    os.makedirs(RESULTS_DIR, exist_ok=True)
    os.makedirs(DOCS_DIR, exist_ok=True)

    calib_ok, calib_rows = check_calibracao()
    print()

    voo_real = load_inventario_voo_real()
    rows = []
    for r in voo_real:
        c = classify_cycle(r['log_id'], r['ciclo_idx'], float(r['t_arme']), float(r['t_disarme']),
                            float(r['t_touchdown_ref']))
        rows.append(c)
        print(f"{c['log_id']}_{c['ciclo_idx']}: veredito={c['veredito']} (conf={c['confianca']}) "
              f"ldet={c['ldet_sinal']} atitude={c['atitude_sinal']} decaimento={c['decaimento_sinal']}")

    csv_path = write_csv(rows)
    print(f'\nclassificacao_ciclos.csv ({len(rows)} linhas) -> {csv_path}')

    report_path = write_report(rows, calib_ok, calib_rows, voo_real)
    print(f'CLASSIFICACAO_LOGS_EXPANDIDA.md -> {report_path}')

    return calib_ok, rows


if __name__ == '__main__':
    ok, _ = main()
    sys.exit(0 if ok else 1)
