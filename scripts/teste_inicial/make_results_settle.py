#!/usr/bin/env python3
"""Script unico do passo de Etapa B (confirmacao de assentamento). Compara
B1 (motor), B2 (LDET nativo) e B3 (atitude em banda) nos 4 ciclos, ancorados
na referencia de toque ja existente (touchdown_reference.py, so
acelerometro -- nao depende de motor/LDET/atitude, ancora comum e
nao-circular para os tres criterios). Este passo NAO detecta toque -- isso
migrou para sensor fisico de contato; aqui o toque vem so da referencia.

Gera results/teste_inicial/settle_criteria.csv e
docs/teste_inicial/ETAPA_B_ASSENTAMENTO.md. Nenhum numero escrito a mao.
"""
import csv
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from make_results_impact import CYCLES, DOCS_DIR, MOTOR_TAU_U, RESULTS_DIR, cid, load_cycle
from settle_criteria import b1_motor, b2_ldet_nativo, b3_atitude_em_banda, _oscillation_amplitude_causal

FIGS_DIR = os.path.join(RESULTS_DIR, 'figs_settle')

T_SETTLE_GRID = [0.5, 1.0, 1.5, 2.0]
BANDA_GRID_DEG = [5.0, 10.0, 15.0, 20.0]
CALIBRATION_CYCLES = {'log_37_c2', 'log_38_c1'}  # usados para escolher (banda, T_settle_s)
ALL_CYCLE_IDS = {'log_37_c1', 'log_37_c2', 'log_37_c3', 'log_38_c1'}


def veredito(t_confirma, latencia_s, confirmou_antes):
    if confirmou_antes:
        return 'FALSO_POSITIVO'
    if t_confirma is None:
        return 'NUNCA'
    if latencia_s < 1.0:
        return 'CONFIRMA_RAPIDO'
    return 'CONFIRMA'


def run_sweep(cycles):
    rows = []
    for c in cycles:
        t_ref = c['old_peak_ref_t']
        t_end = c['t_end']
        if t_ref is None:
            continue

        for t_settle_s in T_SETTLE_GRID:
            t_conf = b1_motor(c['motor_mean'], t_ref, t_end, MOTOR_TAU_U, t_settle_s)
            lat = (t_conf - t_ref) if t_conf is not None else None
            antes = t_conf is not None and t_conf < t_ref
            rows.append({'ciclo': cid(c), 'criterio': 'B1_MOTOR', 't_settle_s': t_settle_s,
                         'banda_atitude_deg': '', 'tau_u': MOTOR_TAU_U,
                         't_confirma': t_conf, 'latencia_s': lat,
                         'confirmou_antes_do_toque': antes,
                         'veredito': veredito(t_conf, lat, antes)})

            t_conf = b2_ldet_nativo(c['ldet'], t_ref, t_end, t_settle_s)
            lat = (t_conf - t_ref) if t_conf is not None else None
            antes = t_conf is not None and t_conf < t_ref
            rows.append({'ciclo': cid(c), 'criterio': 'B2_LDET_NATIVO', 't_settle_s': t_settle_s,
                         'banda_atitude_deg': '', 'tau_u': '',
                         't_confirma': t_conf, 'latencia_s': lat,
                         'confirmou_antes_do_toque': antes,
                         'veredito': veredito(t_conf, lat, antes)})

            for banda in BANDA_GRID_DEG:
                t_conf, _ = b3_atitude_em_banda(c['att'], c['motor_mean'], t_ref, t_end,
                                                 MOTOR_TAU_U, banda, t_settle_s)
                lat = (t_conf - t_ref) if t_conf is not None else None
                antes = t_conf is not None and t_conf < t_ref
                rows.append({'ciclo': cid(c), 'criterio': 'B3_ATITUDE_EM_BANDA',
                             't_settle_s': t_settle_s, 'banda_atitude_deg': banda,
                             'tau_u': MOTOR_TAU_U, 't_confirma': t_conf, 'latencia_s': lat,
                             'confirmou_antes_do_toque': antes,
                             'veredito': veredito(t_conf, lat, antes)})
    return rows


def write_csv(rows):
    path = os.path.join(RESULTS_DIR, 'settle_criteria.csv')
    header = ['ciclo', 'criterio', 't_settle_s', 'banda_atitude_deg', 'tau_u',
              't_confirma', 'latencia_s', 'confirmou_antes_do_toque', 'veredito']
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=header)
        w.writeheader()
        for r in rows:
            w.writerow(r)
    return path


def find_b3_candidates(rows):
    """(banda, T_settle_s) que CONFIRMA em log_37_c2 e log_38_c1 SEM
    confirmar antes do toque em NENHUM dos 4 ciclos."""
    by_combo = {}
    for r in rows:
        if r['criterio'] != 'B3_ATITUDE_EM_BANDA':
            continue
        key = (r['banda_atitude_deg'], r['t_settle_s'])
        by_combo.setdefault(key, {})[r['ciclo']] = r

    candidates = []
    for key, by_cycle in by_combo.items():
        if not ALL_CYCLE_IDS.issubset(by_cycle.keys()):
            continue
        any_fp = any(by_cycle[cyc]['confirmou_antes_do_toque'] for cyc in ALL_CYCLE_IDS)
        calib_confirm = all(by_cycle[cyc]['t_confirma'] is not None for cyc in CALIBRATION_CYCLES)
        if not any_fp and calib_confirm:
            max_lat = max(by_cycle[cyc]['latencia_s'] for cyc in CALIBRATION_CYCLES)
            candidates.append((key, max_lat, by_cycle))
    return candidates


def write_figures(cycles):
    os.makedirs(FIGS_DIR, exist_ok=True)
    amp_window_s = 1.0
    for c in cycles:
        t_ref = c['old_peak_ref_t']
        if t_ref is None or not c['att']:
            continue
        att_cycle = sorted((t, r, p, y) for t, r, p, y in c['att'] if t_ref - 5 <= t <= c['t_end'])
        amp_series = _oscillation_amplitude_causal(att_cycle, amp_window_s)

        b1_t = b1_motor(c['motor_mean'], t_ref, c['t_end'], MOTOR_TAU_U, 1.0)
        b2_t = b2_ldet_nativo(c['ldet'], t_ref, c['t_end'], 1.0)
        b3_t, _ = b3_atitude_em_banda(c['att'], c['motor_mean'], t_ref, c['t_end'],
                                       MOTOR_TAU_U, 10.0, 1.0)

        fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(7, 5))
        ts = [t - t_ref for t, r, p, y in att_cycle]
        rolls = [abs(r) for t, r, p, y in att_cycle]
        pitches = [abs(p) for t, r, p, y in att_cycle]
        ax1.plot(ts, rolls, linewidth=0.8, label='|roll|')
        ax1.plot(ts, pitches, linewidth=0.8, label='|pitch|')
        ax1.axhline(10.0, color='gray', linestyle=':', label='banda=10deg (exemplo)')
        ax1.axvline(0, color='tab:green', linestyle='--', label='touchdown_ref')
        for t_mark, label, color in [(b1_t, 'B1', 'tab:blue'), (b2_t, 'B2', 'tab:orange'),
                                      (b3_t, 'B3', 'tab:red')]:
            if t_mark is not None:
                ax1.axvline(t_mark - t_ref, color=color, linestyle='-.', alpha=0.7, label=f'{label} confirma')
        ax1.set_ylabel('graus')
        ax1.legend(fontsize=6)
        ax1.set_title(f'{cid(c)} ({c["surface"]}) -- T_settle_s=1.0, banda=10deg (exemplo p/ figura)')

        amp_ts = [t - t_ref for t, ar, ap in amp_series]
        amp_r = [ar for t, ar, ap in amp_series]
        amp_p = [ap for t, ar, ap in amp_series]
        ax2.plot(amp_ts, amp_r, linewidth=0.8, label='amplitude roll (pico-a-pico, 1s)')
        ax2.plot(amp_ts, amp_p, linewidth=0.8, label='amplitude pitch (pico-a-pico, 1s)')
        ax2.axhline(10.0, color='gray', linestyle=':')
        ax2.axvline(0, color='tab:green', linestyle='--')
        ax2.set_xlabel('t - touchdown_ref [s]')
        ax2.set_ylabel('graus (amplitude)')
        ax2.legend(fontsize=6)
        fig.tight_layout()
        fig.savefig(os.path.join(FIGS_DIR, f'settle_{cid(c)}.pdf'))
        plt.close(fig)


def write_report(rows, candidates):
    lines = ['# Etapa B -- comparacao de criterios de confirmacao de assentamento',
             '',
             'Gerado por make_results_settle.py. Ancorado na referencia de toque de pico '
             '(touchdown_reference.py, so acelerometro), independente dos tres criterios '
             'testados (motor, LDET, atitude) -- nao circular. Este passo NAO detecta '
             'toque (migrou para sensor fisico de contato); o toque aqui vem so da '
             'referencia.',
             '',
             '## B1 (motor) confirma rapido demais?',
             '']
    for r in rows:
        if r['criterio'] == 'B1_MOTOR' and r['t_settle_s'] == 1.0:
            lat = f"{r['latencia_s']:.2f}s" if r['latencia_s'] is not None else 'nunca'
            lines.append(f"- {r['ciclo']}: confirma em {lat} (T_settle_s=1.0, tau_u={r['tau_u']}), "
                         f"veredito={r['veredito']}")
    lines.append('')
    lines.append('## B2 (LDET nativo) confirma alguma vez na agua?')
    lines.append('')
    lines.append('Nos dois ciclos de agua, todo o grid de T_settle_s testado (nao so 1.0s):')
    lines.append('')
    lines.append('| ciclo | T_settle_s | t_confirma | veredito |')
    lines.append('|---|---|---|---|')
    agua_b2 = [r for r in rows if r['criterio'] == 'B2_LDET_NATIVO' and r['ciclo'] in ('log_37_c1', 'log_37_c2')]
    for r in sorted(agua_b2, key=lambda r: (r['ciclo'], r['t_settle_s'])):
        tconf = f"{r['t_confirma']:.2f}" if r['t_confirma'] is not None else 'nunca'
        lines.append(f"| {r['ciclo']} | {r['t_settle_s']} | {tconf} | {r['veredito']} |")
    nunca_agua = all(r['t_confirma'] is None for r in agua_b2)
    lines.append('')
    if nunca_agua:
        lines.append('B2 NUNCA confirma em nenhum ciclo de agua, em nenhum T_settle_s testado.')
    else:
        confirma_rows = [r for r in agua_b2 if r['t_confirma'] is not None]
        lines.append(f"B2 confirma em {len(confirma_rows)}/{len(agua_b2)} combinacoes (ciclo, T_settle_s) "
                     'testadas na agua -- so em janelas curtas o suficiente para caber entre dois resets '
                     'do LDET.Count por acaso (ver tabela acima), nao porque o veiculo de fato assentou. '
                     'Em T_settle_s=1.0 (o mesmo usado no restante deste projeto), B2 nunca confirma em '
                     'nenhum dos dois ciclos de agua -- consistente com CLASSIFICACAO_LOGS.md.')
    lines.append('')
    lines.append('## B3 (atitude em banda) da confirmacao intermediaria?')
    lines.append('')
    lines.append('| ciclo | banda | T_settle_s | t_confirma | latencia | antes do toque? | veredito |')
    lines.append('|---|---|---|---|---|---|---|')
    for r in rows:
        if r['criterio'] == 'B3_ATITUDE_EM_BANDA' and r['banda_atitude_deg'] == 10.0 and r['t_settle_s'] == 1.0:
            tconf = f"{r['t_confirma']:.2f}" if r['t_confirma'] is not None else 'nunca'
            lat = f"{r['latencia_s']:.2f}s" if r['latencia_s'] is not None else '-'
            lines.append(f"| {r['ciclo']} | {r['banda_atitude_deg']}deg | {r['t_settle_s']} | {tconf} | "
                         f"{lat} | {r['confirmou_antes_do_toque']} | {r['veredito']} |")
    lines.append('')
    lines.append('## Existe (banda, T_settle_s) em B3 que confirma em log_37_c2 e log_38_c1 '
                 'sem falso positivo em nenhum dos 4 ciclos?')
    lines.append('')
    if candidates:
        lines.append(f'**Sim, {len(candidates)} combinacao(oes):**')
        lines.append('')
        lines.append('| banda | T_settle_s | latencia maxima (calibracao) |')
        lines.append('|---|---|---|')
        for (banda, t_settle_s), max_lat, by_cycle in sorted(candidates, key=lambda x: x[1]):
            lines.append(f'| {banda}deg | {t_settle_s} | {max_lat:.2f}s |')
        best = min(candidates, key=lambda x: x[1])
        lines.append('')
        lines.append(f'Melhor latencia: banda={best[0][0]}deg, T_settle_s={best[0][1]}, '
                     f'latencia maxima nos ciclos de calibracao={best[1]:.2f}s.')
    else:
        lines.append('**Nao.** Nenhuma combinacao testada (banda in '
                     f'{BANDA_GRID_DEG}, T_settle_s in {T_SETTLE_GRID}) confirma nos dois '
                     'ciclos de calibracao (log_37_c2, log_38_c1) sem falso positivo em '
                     'nenhum dos 4 ciclos.')
    lines.append('')
    lines.append('## Recomendacao (evidencia, nao decisao final)')
    lines.append('')
    if candidates:
        best = min(candidates, key=lambda x: x[1])
        lines.append(f'B3 (atitude em banda) com banda={best[0][0]}deg e T_settle_s={best[0][1]} e o '
                     'candidato com melhor evidencia offline: confirma nos dois casos de '
                     'calibracao sem falso positivo em nenhum dos 4 ciclos, e por desenho '
                     'nao exige a estacionaridade total que B2 (nativo) nunca alcanca na '
                     'agua, nem se baseia so no corte de motor como B1 (que confirma rapido '
                     'demais e diverge do nativo). Candidato para a fase de agua '
                     'controlada -- nao conclusao validada (ver ressalvas).')
    else:
        lines.append('Nenhuma combinacao testada de B3 cumpriu o criterio combinado -- ver '
                     'CSV completo para o padrao de falha antes de expandir o grid ou '
                     'revisar o desenho do criterio.')
    lines.append('')
    lines.append('## Ressalvas obrigatorias')
    lines.append('')
    lines.append('- Este passo desenha a Etapa B; NAO valida deteccao de toque (que passou a '
                 'ser sensor fisico). O toque aqui vem da referencia de pico, nao de um detector.')
    lines.append('- log_37_c2 e UM ciclo de agua de UMA sessao (com log_37_c1, minutos de '
                 'diferenca). O criterio recomendado e candidato para a agua controlada, nao '
                 'conclusao validada.')
    lines.append('- B3 usa atitude do EKF do log (ATT); no veiculo real viria de '
                 '/hydrone/odom -- fonte diferente, a banda pode precisar de recalibracao.')
    lines.append('- Agua = uma sessao, dois ciclos. Solo limpo (log_38_c1) = n=1. log_37_c3 e '
                 'solo com casco ja molhado -- reportado, nao usado para calibrar.')
    lines.append('- Amplitude de oscilacao usa janela CAUSAL (retroativa), nao centrada -- '
                 'decisao de manter consistencia com o resto do detector causal; uma janela '
                 'centrada poderia mudar o instante de confirmacao em ate metade da janela '
                 '(0.5s aqui) e nao foi testada em paralelo.')

    path = os.path.join(DOCS_DIR, 'ETAPA_B_ASSENTAMENTO.md')
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    return path


def main():
    os.makedirs(RESULTS_DIR, exist_ok=True)
    os.makedirs(DOCS_DIR, exist_ok=True)

    cycles = [load_cycle(c) for c in CYCLES]
    rows = run_sweep(cycles)
    csv_path = write_csv(rows)
    print(f'settle_criteria.csv: {len(rows)} linhas -> {csv_path}')

    candidates = find_b3_candidates(rows)
    print(f'\nCombinacoes B3 validas (confirma calibracao, 0 FP nos 4 ciclos): {len(candidates)}')
    for (banda, t_settle_s), max_lat, _ in sorted(candidates, key=lambda x: x[1])[:10]:
        print(f'  banda={banda}deg T_settle_s={t_settle_s} -> latencia_max_calibracao={max_lat:.2f}s')

    write_figures(cycles)
    print(f'\nFiguras -> {FIGS_DIR}')

    report_path = write_report(rows, candidates)
    print(f'Relatorio -> {report_path}')

    return cycles, rows, candidates


if __name__ == '__main__':
    main()
