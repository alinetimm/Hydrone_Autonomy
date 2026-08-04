#!/usr/bin/env python3
"""Tarefa 3 da expansao do dataset: roda o detector causal (acc_dev_from_g_max,
limiar por-ciclo calibrado no proprio ruido de voo -- P99, mesma definicao de
threshold_candidate() em make_results_impact.py) sobre os 4 ciclos de agua
confirmados pela usuaria apos revisao da Tarefa 2:

  log_37_c1  agua, confianca alta   (caso suave original)
  log_37_c2  agua, confirmada       (isento do filtro de voo real de 8s --
                                      dur=4.9s, mas e toque confirmado)
  log_36_c7  agua, confianca alta
  log_36_c2  agua, confianca MEDIA  (decaimento apontou solo -- ver ressalva)

4 ciclos = UMA campanha, UM dia, UMA condicao (descidas suaves). Consistencia
dentro da campanha, NAO replicacao entre sessoes independentes -- linguagem
mantida em toda saida deste script.

Harness reusado sem alteracao: extract_bin_log.py (leitura), impact_features.py
(feature acc_dev_from_g_max), touchdown_ref_altmotor.py (referencia
altitude+motor), e a logica de regime/limiar/disparo ja congelada em espirito
em make_results_impact.py (regime_series, threshold_candidate, check_firing --
importadas, nao reimplementadas). Nenhum numero escrito a mao: t_arme/t_disarme
vem de results/teste_inicial/inventario_ciclos.csv (Tarefa 1)."""
import csv
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from extract_bin_log import N_MOTORS, acc_magnitude, extract
from impact_features import FEATURES, build_feature_context
from make_results_impact import REGIME_GAP_S, check_firing, regime_series, threshold_candidate
from touchdown_ref_altmotor import find_touchdown_ref_altmotor

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DATA_LOGS_DIR = os.path.join(REPO_ROOT, 'data', 'logs')
RESULTS_DIR = os.path.join(REPO_ROOT, 'results', 'teste_inicial')
DOCS_DIR = os.path.join(REPO_ROOT, 'docs', 'teste_inicial')

POST_DISARM_MARGIN_S = 5.0   # mesma folga de make_results_impact.load_cycle
W_FEATURE_S = 0.5            # mesma janela de F1/F2/F3/F4b (consistencia visual)
TOUCHDOWN_POST_MARGIN_S = 2.0  # mesma margem de check_firing (make_results_impact.py)

WATER_CYCLES = [
    {'log_id': 'log_37', 'ciclo_idx': 'c1', 'confianca_classificacao': 'alta',
     'nota': 'caso suave original'},
    {'log_id': 'log_37', 'ciclo_idx': 'c2', 'confianca_classificacao': 'confirmada',
     'nota': "isento do filtro de voo real de 8s (dur=4.9s), agua confirmada"},
    {'log_id': 'log_36', 'ciclo_idx': 'c7', 'confianca_classificacao': 'alta', 'nota': ''},
    {'log_id': 'log_36', 'ciclo_idx': 'c2', 'confianca_classificacao': 'MEDIA',
     'nota': 'decaimento do transiente apontou solo na Tarefa 2 -- ressalva obrigatoria'},
]


def _load_inventario_times():
    path = os.path.join(RESULTS_DIR, 'inventario_ciclos.csv')
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {(r['log_id'], r['ciclo_idx']): (float(r['t_arme']), float(r['t_disarme'])) for r in rows}


def load_water_cycle(log_id, ciclo_idx, t_arme, t_disarme):
    path = os.path.join(DATA_LOGS_DIR, f'{log_id}_UnknownDate.bin')
    data = extract(path, n_motors=N_MOTORS)
    t_end = t_disarme + POST_DISARM_MARGIN_S
    imu_acc = [x for x in data['imu_acc'] if t_arme <= x[0] <= t_end]
    acc_mag = [x for x in acc_magnitude(data['imu_acc']) if t_arme <= x[0] <= t_end]
    att = [x for x in data['att'] if t_arme <= x[0] <= t_end]
    ref = find_touchdown_ref_altmotor(data['climb_rate'], data['motor_mean'], t_arme, t_disarme)
    return {'t_arme': t_arme, 't_disarme': t_disarme, 't_end': t_end,
            'imu_acc': imu_acc, 'acc_mag': acc_mag, 'att': att, 'ref': ref}


def first_fire_time(series, threshold, window_start, window_end):
    prev = False
    for t, v in sorted(series):
        cur = v > threshold
        if cur and not prev and window_start <= t <= window_end:
            return t
        prev = cur
    return None


def analyze_cycle(spec):
    log_id, ciclo_idx = spec['log_id'], spec['ciclo_idx']
    t_arme, t_disarme = _load_inventario_times()[(log_id, ciclo_idx)]
    c = load_water_cycle(log_id, ciclo_idx, t_arme, t_disarme)
    t_ref = c['ref']['t_ref']

    row = {'ciclo': f'{log_id}_{ciclo_idx}', 'log_id': log_id, 'ciclo_idx': ciclo_idx,
           'confianca_classificacao_agua': spec['confianca_classificacao'],
           't_arme': t_arme, 't_disarme': t_disarme,
           't_touchdown_ref': t_ref, 'ref_confianca_altmotor': c['ref']['confidence']}

    if t_ref is None:
        row.update({'limiar_por_ciclo': '', 'pico_toque': '', 'snr': '', 'separa_do_ruido': '',
                    'toque_e_maior_pico_do_ciclo': '', 'latencia_s': '', 'n_amostras_voo': 0,
                    'nota': 'touchdown_ref indefinido -- ' + c['ref']['note']})
        return row

    ctx = build_feature_context(c['imu_acc'], c['acc_mag'], c['att'])
    series = FEATURES['acc_dev_from_g_max']['compute'](ctx, W_FEATURE_S)

    voo, pos = regime_series(series, t_arme, t_ref, t_disarme, c['t_end'])
    voo_vals = [v for _, v in voo]
    thr = threshold_candidate(voo_vals)

    window_start, window_end = t_ref - REGIME_GAP_S, t_disarme + TOUCHDOWN_POST_MARGIN_S
    in_window = [(t, v) for t, v in series if window_start <= t <= window_end]
    pico_toque = max((v for _, v in in_window), default=None)

    whole_cycle = [(t, v) for t, v in series if t_arme <= t <= c['t_end']]
    global_max_t, global_max_v = max(whole_cycle, key=lambda tv: tv[1]) if whole_cycle else (None, None)
    toque_e_maior = (window_start <= global_max_t <= window_end) if global_max_t is not None else None

    fires_at, false_before = None, None
    latencia = ''
    snr = ''
    if thr is not None and pico_toque is not None:
        snr = pico_toque / thr
        fires_at, false_before = check_firing(series, thr, t_ref, t_disarme, lead_s=REGIME_GAP_S)
        if fires_at:
            t_fire = first_fire_time(series, thr, window_start, window_end)
            latencia = (t_fire - t_ref) if t_fire is not None else ''

    row.update({
        'limiar_por_ciclo': thr if thr is not None else '',
        'pico_toque': pico_toque if pico_toque is not None else '',
        'snr': snr,
        'separa_do_ruido': fires_at if fires_at is not None else '',
        'toque_e_maior_pico_do_ciclo': toque_e_maior,
        'maior_pico_do_ciclo': global_max_v if global_max_v is not None else '',
        'maior_pico_t': global_max_t if global_max_t is not None else '',
        'latencia_s': latencia,
        'n_amostras_voo': len(voo_vals),
        'nota': spec['nota'],
    })
    return row


def write_csv(rows):
    path = os.path.join(RESULTS_DIR, 'reteste_expandido.csv')
    header = ['ciclo', 'log_id', 'ciclo_idx', 'confianca_classificacao_agua',
              't_arme', 't_disarme', 't_touchdown_ref', 'ref_confianca_altmotor',
              'limiar_por_ciclo', 'pico_toque', 'snr', 'separa_do_ruido',
              'toque_e_maior_pico_do_ciclo', 'maior_pico_do_ciclo', 'maior_pico_t',
              'latencia_s', 'n_amostras_voo', 'nota']
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=header)
        w.writeheader()
        for r in rows:
            w.writerow(r)
    return path


def summarize(rows):
    valid = [r for r in rows if r['limiar_por_ciclo'] != '']
    n_separa = sum(1 for r in valid if r['separa_do_ruido'] is True)
    n_falha = len(valid) - n_separa
    thrs = [r['limiar_por_ciclo'] for r in valid]
    thr_min, thr_max = min(thrs), max(thrs)
    razao = thr_max / thr_min if thr_min else None
    n_toque_maior = sum(1 for r in valid if r['toque_e_maior_pico_do_ciclo'] is True)
    n_voo_maior = len(valid) - n_toque_maior
    return {
        'n_total': len(valid), 'n_separa': n_separa, 'n_falha': n_falha,
        'thr_min': thr_min, 'thr_max': thr_max, 'razao': razao,
        'n_toque_maior': n_toque_maior, 'n_voo_maior': n_voo_maior,
    }


def write_relatorio_secao(rows, summary):
    lines = [
        '## 7. Re-teste com amostra expandida (4 transicoes suaves, mesma campanha)',
        '',
        '**Natureza da amostra**: os 4 ciclos de agua abaixo sao TODOS da mesma '
        'campanha, mesmo dia, mesma condicao operacional (descida suave passando '
        'pela agua). Isto e CONSISTENCIA dentro de uma campanha, NAO replicacao '
        'entre sessoes independentes -- nao generaliza para outro estado de mar, '
        'outro dia ou outra condicao. O ganho real da expansao sao os 2 ciclos '
        'novos de log_36 (c2, c7); log_37 (c1, c2) ja era o par original do Teste '
        'Inicial. A amostra de agua dobra de 2 para 4 ciclos, nao de 2 para uma '
        'duzia.',
        '',
        '| ciclo | confianca (classificacao agua) | limiar por-ciclo (P99 voo) | '
        'pico do toque | SNR | separa do ruido? | toque e o maior pico do ciclo? | '
        'latencia |',
        '|---|---|---|---|---|---|---|---|',
    ]
    for r in rows:
        if r['limiar_por_ciclo'] == '':
            lines.append(f"| {r['ciclo']} | {r['confianca_classificacao_agua']} | -- | -- | -- | "
                         f"-- | -- | {r['nota']} |")
            continue
        lat = f"{r['latencia_s']:.2f}s" if isinstance(r['latencia_s'], float) else 'N/A (nao separa)'
        lines.append(
            f"| {r['ciclo']} | {r['confianca_classificacao_agua']} | {r['limiar_por_ciclo']:.3f} | "
            f"{r['pico_toque']:.3f} | {r['snr']:.2f} | {'SIM' if r['separa_do_ruido'] else 'nao'} | "
            f"{'SIM' if r['toque_e_maior_pico_do_ciclo'] else 'nao'} | {lat} |")
    lines.append('')

    lines.append(f"**3a.** {summary['n_separa']}/{summary['n_total']} ciclos separam o pico do toque "
                 f"do proprio ruido de voo (SNR>1, limiar P99 do proprio voo); "
                 f"{summary['n_falha']}/{summary['n_total']} nao separam.")
    lines.append('')
    lines.append(f"**3b.** Limiar por-ciclo varia entre {summary['thr_min']:.3f} e "
                 f"{summary['thr_max']:.3f} m/s^2 entre os 4 -- razao de "
                 f"**{summary['razao']:.2f}x** ATE dentro da mesma campanha/condicao. "
                 f"Controlar o dia/condicao nao torna o limiar previsivel.")
    lines.append('')
    lines.append(f"**3c.** Em {summary['n_toque_maior']}/{summary['n_total']} ciclos o toque e o MAIOR "
                 f"pico do ciclo; em {summary['n_voo_maior']}/{summary['n_total']} ha um pico de voo "
                 f"maior que o do toque (o problema de log_37_c1 se repete/nao se repete nos demais, "
                 f"ver tabela acima).")
    lines.append('')
    lat_rows = [r for r in rows if isinstance(r['latencia_s'], float)]
    if lat_rows:
        lat_txt = ', '.join(f"{r['ciclo']}={r['latencia_s']:.2f}s" for r in lat_rows)
        lines.append(f'**3d.** Latencia nos ciclos onde separa: {lat_txt} '
                     '(t_disparo - touchdown_ref; negativo = dispara antes do assentamento '
                     'medido por altitude+motor, fisicamente esperado, ver check_firing() em '
                     'make_results_impact.py).')
    else:
        lines.append('**3d.** Nenhum ciclo separou -- latencia nao se aplica.')
    lines.append('')

    if summary['n_falha'] >= 3:
        veredicto = ('**(a) O detector falha pelo mesmo mecanismo de log_37_c1 em 3 ou mais dos 4 '
                     'ciclos** -- o nao-funciona deixa de ser medido em 1 caso e passa a ser medido '
                     f"em {summary['n_falha']}/{summary['n_total']} repeticoes reais da mesma condicao "
                     'operacional (descida suave).')
    else:
        veredicto = ('**(b) O detector separa em PARTE dos 4 ciclos** -- "suave" nao e uma categoria '
                     f"unica de resposta do detector: {summary['n_separa']}/{summary['n_total']} "
                     'separam e '
                     f"{summary['n_falha']}/{summary['n_total']} nao, a fronteira de deteccao passa "
                     'dentro da propria operacao suave, nao entre "suave" e "firme".')
    lines.append(f'**VEREDITO:** {veredicto}')
    lines.append('')
    lines.append('**Ressalvas obrigatorias**: 4 ciclos = 1 campanha / 1 dia / 1 condicao -- '
                 'consistencia, nao replicacao entre sessoes; NAO generaliza para outro estado '
                 'de mar. log_36_c2 entra com confianca MEDIA na classificacao agua/solo da '
                 'Tarefa 2 (o sinal de decaimento do transiente apontou solo; os sinais de LDET '
                 'e atitude apontaram agua) -- qualquer leitura deste ciclo deve carregar essa '
                 'ressalva. A referencia de toque ainda e altitude+motor '
                 '(`touchdown_ref_altmotor.py`), nao uma fonte independente no nivel de '
                 'video/rangefinder/sensor de molhamento -- essas ficam para a agua controlada. '
                 'De-risco offline, nao prova.')
    return lines


def main():
    os.makedirs(RESULTS_DIR, exist_ok=True)

    rows = [analyze_cycle(spec) for spec in WATER_CYCLES]
    for r in rows:
        print(f"{r['ciclo']} (conf={r['confianca_classificacao_agua']}): "
              f"t_ref={r['t_touchdown_ref']} thr={r['limiar_por_ciclo']} "
              f"pico_toque={r['pico_toque']} snr={r['snr']} separa={r['separa_do_ruido']} "
              f"toque_e_maior={r['toque_e_maior_pico_do_ciclo']} latencia={r['latencia_s']}")

    csv_path = write_csv(rows)
    print(f'\nreteste_expandido.csv ({len(rows)} linhas) -> {csv_path}')

    summary = summarize(rows)
    print(f'\nResumo: {summary}')

    secao = write_relatorio_secao(rows, summary)
    relatorio_path = os.path.join(DOCS_DIR, 'RELATORIO_FUNCIONAMENTO.md')
    with open(relatorio_path) as f:
        content = f.read()
    marker = '## 7. Indice de figuras'
    if marker not in content:
        raise RuntimeError(f'marcador "{marker}" nao encontrado em {relatorio_path}')
    before, after = content.split(marker, 1)
    new_content = (before.rstrip('\n') + '\n\n' + '\n'.join(secao).rstrip('\n')
                  + '\n\n' + '## 8. Indice de figuras' + after)
    with open(relatorio_path, 'w') as f:
        f.write(new_content)
    print(f'Secao 7 (re-teste expandido) inserida antes do indice de figuras '
         f'(renumerado para 8) -> {relatorio_path}')

    return rows, summary


if __name__ == '__main__':
    main()
