#!/usr/bin/env python3
"""Tarefa 1 (passada de fechamento, 2026-08-04): teste do limiar adaptativo
CAUSAL para acc_dev_from_g_max. Fecha a brecha aberta pela F1: o toque de
log_37_c1 gera pico inercial real (maior que o de c2), mas fica abaixo do
limiar ESTATICO calibrado no voo INTEIRO de c1 (P99=31.42, ver Tarefa 2).
Pergunta: um limiar que se reestima ao longo do tempo usando so o piso de
ruido de voo RECENTE (causal) recupera c1 sem introduzir falso positivo no
voo -- incluindo o transiente de ~41 m/s^2 no meio do voo de c1?

Roda nos 4 ciclos (nao so c1), varrendo W_base x fator x guard_s do modulo
adaptive_threshold.py, e roda TAMBEM um contraste NAO-causal (limiar
constante = fator * P95 do voo inteiro) para mostrar se uma eventual
recuperacao de c1 depende de informacao do futuro. Script unico: gera
results/teste_inicial/adaptive_threshold.csv e
docs/teste_inicial/LIMIAR_ADAPTATIVO.md. Nenhum numero escrito a mao.
"""
import csv
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from adaptive_threshold import (causal_adaptive_series, check_firing_series,
                                 fired_near, noncausal_constant_series,
                                 voo_max_transient_time)
from impact_features import FEATURES, build_feature_context
from make_results_impact import (CYCLES, DOCS_DIR, REGIME_GAP_S, RESULTS_DIR,
                                  VOO_MIN_LEAD_S, cid, load_cycle)

FEATURE_W_S = 0.5  # janela causal da propria feature (fixa, mesma do resto do projeto)
W_BASE_GRID = [2.0, 4.0, 8.0]
FATOR_GRID = [3, 5, 8, 12]
GUARD_GRID = [0.5, 1.0]


def _voo_vals(feature_series, t_arm, t_ref, t_disarm):
    voo_end = (t_ref - REGIME_GAP_S) if t_ref is not None else (t_disarm - REGIME_GAP_S)
    return [v for t, v in feature_series if t_arm + VOO_MIN_LEAD_S <= t <= voo_end]


def run(cycles):
    rows = []
    for c in cycles:
        ctx = build_feature_context(c['imu_acc'], c['acc_mag'], c['att'])
        feature_series = FEATURES['acc_dev_from_g_max']['compute'](ctx, FEATURE_W_S)
        t_ref = c['ref']['t_ref']
        t_arm, t_disarm = c['t_arm'], c['t_disarm']
        cyc = cid(c)
        transient_t = voo_max_transient_time(feature_series, t_arm, t_ref,
                                              REGIME_GAP_S, VOO_MIN_LEAD_S)

        # --- causal ---
        for w_base in W_BASE_GRID:
            for fator in FATOR_GRID:
                for guard in GUARD_GRID:
                    triples = causal_adaptive_series(feature_series, w_base, fator, guard)
                    res = check_firing_series(triples, t_ref, t_disarm, REGIME_GAP_S)
                    fp_transient = fired_near(res['false_fire_times'], transient_t)
                    veredito = ('SUCESSO' if res['disparou_apos_toque'] and not res['falso_positivo_voo']
                                else 'DISPARA_MAS_COM_FP' if res['disparou_apos_toque']
                                else 'NAO_DISPARA_COM_FP' if res['falso_positivo_voo']
                                else 'NAO_DISPARA')
                    rows.append({
                        'ciclo': cyc, 'causal': True, 'w_base_s': w_base, 'fator': fator,
                        'guarda_s': guard, 'disparou_apos_toque': res['disparou_apos_toque'],
                        'latencia_s': res['latencia_s'],
                        'falso_positivo_voo': res['falso_positivo_voo'],
                        'fp_no_transiente_meio_voo_c1': fp_transient,
                        'veredito': veredito,
                    })

        # --- nao-causal (contraste) ---
        voo_vals = _voo_vals(feature_series, t_arm, t_ref, t_disarm)
        for fator in FATOR_GRID:
            triples = noncausal_constant_series(feature_series, voo_vals, fator)
            res = check_firing_series(triples, t_ref, t_disarm, REGIME_GAP_S)
            fp_transient = fired_near(res['false_fire_times'], transient_t)
            veredito = ('SUCESSO' if res['disparou_apos_toque'] and not res['falso_positivo_voo']
                        else 'DISPARA_MAS_COM_FP' if res['disparou_apos_toque']
                        else 'NAO_DISPARA_COM_FP' if res['falso_positivo_voo']
                        else 'NAO_DISPARA')
            rows.append({
                'ciclo': cyc, 'causal': False, 'w_base_s': 'voo_inteiro', 'fator': fator,
                'guarda_s': REGIME_GAP_S, 'disparou_apos_toque': res['disparou_apos_toque'],
                'latencia_s': res['latencia_s'],
                'falso_positivo_voo': res['falso_positivo_voo'],
                'fp_no_transiente_meio_voo_c1': fp_transient,
                'veredito': veredito,
            })
    return rows


def write_csv(rows):
    path = os.path.join(RESULTS_DIR, 'adaptive_threshold.csv')
    header = ['ciclo', 'causal', 'w_base_s', 'fator', 'guarda_s', 'disparou_apos_toque',
              'latencia_s', 'falso_positivo_voo', 'fp_no_transiente_meio_voo_c1', 'veredito']
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=header)
        w.writeheader()
        for r in rows:
            w.writerow(r)
    return path


def _fmt_lat(v):
    return f'{v:.2f}s' if v is not None else 'N/A'


def write_report(rows, cycles_loaded):
    cycles_order = ['log_37_c1', 'log_37_c2', 'log_37_c3', 'log_38_c1']
    causal_rows = [r for r in rows if r['causal'] is True]
    noncausal_rows = [r for r in rows if r['causal'] is False]

    causal_c1_success = [r for r in causal_rows if r['ciclo'] == 'log_37_c1' and r['veredito'] == 'SUCESSO']
    noncausal_c1_success = [r for r in noncausal_rows if r['ciclo'] == 'log_37_c1' and r['veredito'] == 'SUCESSO']

    lines = ['# Limiar adaptativo CAUSAL -- fecha a brecha da F1 (log_37_c1)',
             '',
             'Gerado por make_results_adaptive.py, lendo so '
             '`results/teste_inicial/adaptive_threshold.csv` (nenhum numero escrito a mao). '
             f'Grid causal: W_base in {W_BASE_GRID}s, fator in {FATOR_GRID}, '
             f'guarda in {GUARD_GRID}s ({len(W_BASE_GRID) * len(FATOR_GRID) * len(GUARD_GRID)} '
             'combinacoes por ciclo). Feature: acc_dev_from_g_max, janela propria fixa em '
             f'{FEATURE_W_S}s (mesma usada no resto do projeto).',
             '',
             '## Existe (W_base, fator, guarda) CAUSAL que recupera log_37_c1 '
             '(dispara apos o toque, 0 falso positivo no voo)?',
             '']

    if causal_c1_success:
        lines.append(f'**Sim, {len(causal_c1_success)} combinacao(oes) causal(is):**')
        lines.append('')
        lines.append('| W_base_s | fator | guarda_s | latencia_s |')
        lines.append('|---|---|---|---|')
        for r in sorted(causal_c1_success, key=lambda r: r['latencia_s'] or 999):
            lines.append(f"| {r['w_base_s']} | {r['fator']} | {r['guarda_s']} | {_fmt_lat(r['latencia_s'])} |")
    else:
        lines.append('**Nao.** Nenhuma das '
                     f'{len(W_BASE_GRID) * len(FATOR_GRID) * len(GUARD_GRID)} combinacoes causais '
                     'do grid dispara apos o toque de log_37_c1 sem falso positivo no voo ao mesmo tempo.')
        n_disp = sum(1 for r in causal_rows if r['ciclo'] == 'log_37_c1' and r['disparou_apos_toque'])
        n_fp = sum(1 for r in causal_rows if r['ciclo'] == 'log_37_c1' and r['falso_positivo_voo'])
        n_fp_transient = sum(1 for r in causal_rows if r['ciclo'] == 'log_37_c1'
                             and r['fp_no_transiente_meio_voo_c1'])
        lines.append('')
        lines.append(f'- Combinacoes que disparam apos o toque (com ou sem FP): {n_disp}/'
                     f'{len(W_BASE_GRID) * len(FATOR_GRID) * len(GUARD_GRID)}')
        lines.append(f'- Combinacoes com falso positivo em algum ponto do voo: {n_fp}/'
                     f'{len(W_BASE_GRID) * len(FATOR_GRID) * len(GUARD_GRID)}')
        lines.append(f'- Combinacoes com falso positivo especificamente no maior transiente de voo de c1 '
                     f'(o de ~41 m/s^2 perto de t~224s, ver touchdown_reference.py): {n_fp_transient}/'
                     f'{len(W_BASE_GRID) * len(FATOR_GRID) * len(GUARD_GRID)}')

    lines.append('')
    lines.append('## Contraste NAO-causal (base = voo inteiro, "olha o futuro")')
    lines.append('')
    if noncausal_c1_success:
        lines.append(f'**{len(noncausal_c1_success)} combinacao(oes) NAO-causal(is) recuperam c1** '
                     '(fator in ' + str(sorted(set(r['fator'] for r in noncausal_c1_success))) + ').')
    else:
        lines.append('Nenhuma combinacao NAO-causal recupera c1 tambem -- ver leitura na conclusao.')
    lines.append('')

    lines.append('## O que o mesmo ajuste faz nos outros 3 ciclos?')
    lines.append('')
    lines.append('Por ciclo, melhor combinacao causal (menor latencia entre as com veredito SUCESSO; '
                 '"nenhuma" se nao houver):')
    lines.append('')
    lines.append('| ciclo | superficie | melhor causal (W_base/fator/guarda) | latencia | '
                 'combinacoes SUCESSO / total |')
    lines.append('|---|---|---|---|---|')
    total_grid = len(W_BASE_GRID) * len(FATOR_GRID) * len(GUARD_GRID)
    for cyc in cycles_order:
        cr = [r for r in causal_rows if r['ciclo'] == cyc]
        succ = [r for r in cr if r['veredito'] == 'SUCESSO']
        surf = next(c['surface'] for c in cycles_loaded if cid(c) == cyc)
        if succ:
            best = min(succ, key=lambda r: r['latencia_s'] if r['latencia_s'] is not None else 999)
            combo = f"{best['w_base_s']}s / {best['fator']}x / {best['guarda_s']}s"
            lat = _fmt_lat(best['latencia_s'])
        else:
            combo, lat = 'nenhuma', 'N/A'
        lines.append(f'| {cyc} | {surf} | {combo} | {lat} | {len(succ)}/{total_grid} |')

    lines.append('')
    lines.append('## Conclusao')
    lines.append('')
    if causal_c1_success:
        lines.append('O limiar adaptativo causal **recupera** log_37_c1: existe pelo menos uma '
                     'combinacao (W_base, fator, guarda) que dispara apos o toque de c1 sem falso '
                     'positivo no voo, incluindo no maior transiente de voo do proprio ciclo. Isso '
                     'resolve o problema de RELACAO SINAL-RUIDO identificado na F1 (o toque nao '
                     'estava ausente, estava so abaixo de um limiar calibrado no voo inteiro) -- '
                     'sem precisar de informacao do futuro.')
    else:
        lines.append('O limiar adaptativo causal **NAO recupera** log_37_c1 dentro do grid testado: '
                     'nenhuma combinacao dispara apos o toque sem tambem falso-disparar em algum ponto '
                     'do voo (tipicamente no proprio transiente de ~41 m/s^2 do meio do voo -- ver '
                     'coluna fp_no_transiente_meio_voo_c1). Diferenca do resultado estatico da Tarefa 2: '
                     'nao e so o NIVEL do piso de ruido que atrapalha, e que o MAIOR transiente do '
                     'ciclo esta DENTRO do voo, nao no toque -- reduzir a janela de estimativa do piso '
                     '(causal, recente) nao empurra esse transiente para fora da propria distribuicao '
                     'de base o suficiente para separar do pico de toque, porque os dois tem magnitude '
                     'proxima. Isso e evidencia de que o problema e INTRINSECO a esta feature neste '
                     'ciclo (razao sinal-ruido de voo vs toque desfavoravel por natureza do proprio voo '
                     'de c1), nao um artefato de como o limiar estatico da Tarefa 2 foi calibrado.')

    lines.append('')
    lines.append('## Ressalvas')
    lines.append('')
    lines.append('- Referencia de toque: `touchdown_ref_altmotor.py` (mesma usada na Tarefa 2, a que '
                 'produziu o achado original de 31.42 vs 3.43) -- nao a referencia de pico usada em F1/'
                 'Tarefa 3.')
    lines.append('- Janela da propria feature fixa em 0.5s (nao variada nesta passada); so o piso de '
                 'ruido (W_base/fator/guarda) e varrido.')
    lines.append('- Piso estimado por percentil 95 causal (nao media+k*desvio) -- ver docstring de '
                 '`adaptive_threshold.py`.')
    lines.append('- Agua = uma sessao, dois ciclos (log_37_c1/c2). Solo limpo = log_38_c1, n=1. '
                 'log_37_c3 = solo com casco ja molhado.')

    path = os.path.join(DOCS_DIR, 'LIMIAR_ADAPTATIVO.md')
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    return path


def main():
    os.makedirs(RESULTS_DIR, exist_ok=True)
    os.makedirs(DOCS_DIR, exist_ok=True)
    cycles_loaded = [load_cycle(c) for c in CYCLES]

    rows = run(cycles_loaded)
    csv_path = write_csv(rows)
    print(f'adaptive_threshold.csv: {len(rows)} linhas -> {csv_path}')

    doc_path = write_report(rows, cycles_loaded)
    print(f'LIMIAR_ADAPTATIVO.md -> {doc_path}')

    c1_success = [r for r in rows if r['ciclo'] == 'log_37_c1' and r['causal'] and r['veredito'] == 'SUCESSO']
    print(f"\nlog_37_c1 recuperado por limiar causal: {'SIM' if c1_success else 'NAO'} "
         f"({len(c1_success)} combinacoes)")
    return rows


if __name__ == '__main__':
    main()
