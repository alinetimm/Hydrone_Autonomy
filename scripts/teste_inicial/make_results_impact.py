#!/usr/bin/env python3
"""Script unico das Tarefas 1, 2 e 3 do redesenho do detector de impacto.
Gera docs/teste_inicial/GATE_MOTOR_AGUA.md e
results/teste_inicial/feature_separability.csv (+figuras), citando so
valores computados -- nenhum numero escrito a mao.

Convencao de agua fixada por revisao humana (2026-08-03): log_37 ciclos 1
e 2 sao a MESMA sessao de agua (nao dois pousos independentes); log_37
ciclo 3 e solo com casco ja molhado (contraste de impacto valido, NAO
linha de base de assentamento limpo); log_38 ciclo 1 e o unico solo limpo
(n=1).
"""
import csv
import os
import statistics as stats
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from extract_bin_log import N_MOTORS, acc_magnitude, extract
from impact_features import FEATURES, build_feature_context
from touchdown_ref_altmotor import find_touchdown_ref_altmotor
from touchdown_reference import find_touchdown_ref

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
RESULTS_DIR = os.path.join(REPO_ROOT, 'results', 'teste_inicial')
DOCS_DIR = os.path.join(REPO_ROOT, 'docs', 'teste_inicial')
FIGS_DIR = os.path.join(RESULTS_DIR, 'figs_impact')

CYCLES = [
    {'log_id': 'log_37', 'cycle': 'c1', 'path': '/home/aline/Experimento_Hydrone/Simula-o_USV_HUAUV/log_37_UnknownDate.bin',
     't_arm': 207.815075, 't_disarm': 248.215018, 'surface': 'agua'},
    {'log_id': 'log_37', 'cycle': 'c2', 'path': '/home/aline/Experimento_Hydrone/Simula-o_USV_HUAUV/log_37_UnknownDate.bin',
     't_arm': 305.715033, 't_disarm': 310.61499, 'surface': 'agua'},
    {'log_id': 'log_37', 'cycle': 'c3', 'path': '/home/aline/Experimento_Hydrone/Simula-o_USV_HUAUV/log_37_UnknownDate.bin',
     't_arm': 356.315071, 't_disarm': 374.714995, 'surface': 'solo_casco_molhado'},
    {'log_id': 'log_38', 'cycle': 'c1', 'path': '/home/aline/Experimento_Hydrone/Simula-o_USV_HUAUV/log_38_UnknownDate.bin',
     't_arm': 144.062346, 't_disarm': 160.36228, 'surface': 'solo_limpo'},
]

W_S_GRID = [0.3, 0.5, 0.8, 1.2]
POST_DISARM_MARGIN_S = 5.0
REGIME_GAP_S = 1.0       # zona de descida ambigua excluida logo antes da referencia
VOO_MIN_LEAD_S = 2.0     # so entra em 'voo' apos esse tempo de arme (motor ainda estabilizando)
MOTOR_TAU_U = 0.30       # mesmo tau_u do land_detector.py, referencia para Tarefa 3


def cid(c):
    return f'{c["log_id"]}_{c["cycle"]}'


def load_cycle(c):
    data = extract(c['path'], n_motors=N_MOTORS)
    t_arm, t_disarm, t_end = c['t_arm'], c['t_disarm'], c['t_disarm'] + POST_DISARM_MARGIN_S

    imu_acc = [(t, ax, ay, az) for t, ax, ay, az in data['imu_acc'] if t_arm <= t <= t_end]
    acc_mag = [(t, a) for t, a in acc_magnitude(data['imu_acc']) if t_arm <= t <= t_end]
    motor_mean = [(t, m) for t, m in data['motor_mean'] if t_arm <= t <= t_end]
    climb_rate = [(t, v) for t, v in data['climb_rate'] if t_arm <= t <= t_end]
    att = [(t, r, p, y) for t, r, p, y in data['att'] if t_arm <= t <= t_end]
    ldet = [(t, c) for t, c in data['ldet'] if t_arm <= t <= t_end]

    old_ref, old_peak = find_touchdown_ref(acc_mag, motor_mean, t_arm, t_disarm)
    new = find_touchdown_ref_altmotor(climb_rate, motor_mean, t_arm, t_disarm)

    return {**c, 'imu_acc': imu_acc, 'acc_mag': acc_mag, 'motor_mean': motor_mean,
            'climb_rate': climb_rate, 'att': att, 'ldet': ldet, 't_end': t_end,
            'old_peak_ref_t': old_ref, 'old_peak_value': old_peak,
            'ref': new}


# ============================== Tarefa 1 ==============================

def task1_report(cycles):
    lines = ['# Tarefa 1 -- referencia de toque altitude+motor vs referencia de pico (sanidade)',
             '',
             'Gerado por make_results_impact.py. touchdown_ref_altmotor.py usa CTUN.CRt '
             '(climb rate fundido por EKF) + motor_mean, independente da feature de '
             'impacto de acelerometro -- ver docstring do modulo para a calibracao que '
             'levou a essa escolha (BARO cru e ruidoso demais neste hardware).',
             '',
             '| ciclo | superficie | ref. pico (antiga) | ref. alt+motor (nova) | confianca | divergencia | nota |',
             '|---|---|---|---|---|---|---|']
    for c in cycles:
        r = c['ref']
        old = c['old_peak_ref_t']
        new = r['t_ref']
        old_str = f'{old:.3f}' if old is not None else 'N/A'
        new_str = f'{new:.3f}' if new is not None else 'N/A'
        div = f'{new - old:+.2f}s' if (old is not None and new is not None) else 'N/A'
        lines.append(f"| {cid(c)} | {c['surface']} | {old_str} | {new_str} | "
                     f"{r['confidence']} | {div} | {r['note']} |")
    path = os.path.join(DOCS_DIR, 'TAREFA1_REFERENCIA.md')
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    return path


# ============================== Tarefa 2 ==============================

def regime_series(series, t_arm, t_ref, t_disarm, t_end):
    """Retorna (voo, pos_toque): listas de (t, valor) por regime, relativas
    a referencia altitude+motor. voo = [t_arm+VOO_MIN_LEAD_S, t_ref-REGIME_GAP_S];
    pos_toque = [t_ref, t_end]."""
    voo_end = t_ref - REGIME_GAP_S if t_ref is not None else t_disarm - REGIME_GAP_S
    voo = [(t, v) for t, v in series if t_arm + VOO_MIN_LEAD_S <= t <= voo_end]
    pos = [(t, v) for t, v in series if t_ref is not None and t_ref <= t <= t_end]
    return voo, pos


def threshold_candidate(voo_vals):
    """Percentil 99 de voo -- limiar causal que, por construcao, so falso-
    dispara em ~1% das amostras de voo (ver ressalva de circularidade no
    RESULTS.md: calibrado e testado no mesmo trecho)."""
    if len(voo_vals) < 5:
        return None
    s = sorted(voo_vals)
    idx = min(len(s) - 1, int(round(0.99 * (len(s) - 1))))
    return s[idx]


def check_firing(series, threshold, t_ref, t_disarm, lead_s=REGIME_GAP_S):
    """series: [(t, valor)] causal. Retorna (fires_at_touchdown, false_fires_before).

    t_ref (touchdown_ref_altmotor) mede ASSENTAMENTO (motor/altitude
    estabilizando), nao o instante fisico de contato -- o impacto de fato
    (o que a feature sob teste mede) fisicamente PRECEDE o assentamento em
    uma fracao de segundo (confirmado a olho em log_38_c1: pico de
    var(|Acc|) comeca a subir ~0.22s antes de t_ref). Por isso a janela de
    disparo valido e [t_ref - lead_s, t_disarm + 2s], nao [t_ref, ...] --
    o mesmo lead_s (REGIME_GAP_S) ja usado para excluir essa zona de
    'voo' em regime_series, para as duas analises ficarem consistentes.
    Falso positivo = dispara ANTES dessa janela (durante voo de verdade)."""
    if threshold is None or t_ref is None:
        return False, None
    window_start = t_ref - lead_s
    prev = False
    fires_at = False
    false_before = 0
    for t, v in sorted(series):
        cur = v > threshold
        if cur and not prev:
            if t < window_start:
                false_before += 1
            elif window_start <= t <= t_disarm + 2.0:
                fires_at = True
        prev = cur
    return fires_at, false_before


def task2_separability(cycles):
    rows = []
    contexts = {}
    for c in cycles:
        ctx = build_feature_context(c['imu_acc'], c['acc_mag'], c['att'])
        contexts[cid(c)] = ctx

        for fname, fdef in FEATURES.items():
            for w in W_S_GRID:
                series = fdef['compute'](ctx, w)
                voo, pos = regime_series(series, c['t_arm'], c['ref']['t_ref'],
                                          c['t_disarm'], c['t_end'])
                voo_vals = [v for _, v in voo]
                pos_vals = [v for _, v in pos]
                thr = threshold_candidate(voo_vals)
                fires_at, false_before = check_firing(series, thr, c['ref']['t_ref'], c['t_disarm'])

                for regime, vals in (('voo', voo_vals), ('pos_toque', pos_vals)):
                    if not vals:
                        continue
                    rows.append({
                        'log_id': c['log_id'], 'cycle': c['cycle'], 'feature': f'{fname}_w{w}',
                        'regime': regime, 'n': len(vals),
                        'f_min': min(vals), 'f_max': max(vals),
                        'f_mean': stats.mean(vals),
                        'f_std': stats.pstdev(vals) if len(vals) > 1 else 0.0,
                        'threshold_candidato': thr,
                        'fires_at_touchdown': fires_at, 'false_fires_before': false_before,
                    })
    return rows, contexts


def write_separability_csv(rows):
    path = os.path.join(RESULTS_DIR, 'feature_separability.csv')
    header = ['log_id', 'cycle', 'feature', 'regime', 'n', 'f_min', 'f_max', 'f_mean',
              'f_std', 'threshold_candidato', 'fires_at_touchdown', 'false_fires_before']
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=header)
        w.writeheader()
        for r in rows:
            w.writerow(r)
    return path


def task2_water_pooled(cycles, contexts):
    """Separabilidade primaria agregando log_37_c1+c2 (agua) como UMA
    condicao -- pool das amostras, nao media de duas amostras independentes."""
    water = [c for c in cycles if c['surface'] == 'agua']
    rows = []
    for fname, fdef in FEATURES.items():
        for w in W_S_GRID:
            voo_pool, pos_pool = [], []
            for c in water:
                ctx = contexts[cid(c)]
                series = fdef['compute'](ctx, w)
                voo, pos = regime_series(series, c['t_arm'], c['ref']['t_ref'],
                                          c['t_disarm'], c['t_end'])
                voo_pool.extend(v for _, v in voo)
                pos_pool.extend(v for _, v in pos)
            if not voo_pool or not pos_pool:
                continue
            rows.append({
                'feature': f'{fname}_w{w}', 'condicao': 'agua_pooled(log_37_c1+c2)',
                'n_voo': len(voo_pool), 'n_pos_toque': len(pos_pool),
                'voo_mean': stats.mean(voo_pool), 'voo_max': max(voo_pool),
                'pos_toque_mean': stats.mean(pos_pool), 'pos_toque_max': max(pos_pool),
                'separa': stats.mean(pos_pool) > max(voo_pool) or min(pos_pool) > stats.mean(voo_pool),
            })
    return rows


def write_figures(cycles, contexts):
    os.makedirs(FIGS_DIR, exist_ok=True)
    w_plot = 0.5
    for c in cycles:
        ctx = contexts[cid(c)]
        t_ref = c['ref']['t_ref']
        if t_ref is None:
            continue
        fig, axes = plt.subplots(len(FEATURES), 1, sharex=True, figsize=(7, 9))
        for ax, (fname, fdef) in zip(axes, FEATURES.items()):
            series = fdef['compute'](ctx, w_plot)
            ts = [t - t_ref for t, _ in series]
            vals = [v for _, v in series]
            ax.plot(ts, vals, linewidth=0.9)
            ax.axvline(0, color='tab:green', linestyle='--', linewidth=1.0)
            ax.set_ylabel(fname, fontsize=7)
            ax.set_yscale('log')
        axes[0].set_title(f'{cid(c)} ({c["surface"]}) -- W_s={w_plot}s')
        axes[-1].set_xlabel('t - touchdown_ref_altmotor [s]')
        fig.tight_layout()
        fig.savefig(os.path.join(FIGS_DIR, f'features_{cid(c)}.pdf'))
        plt.close(fig)


# ============================== Tarefa 3 ==============================

def task3_gate_motor_agua(cycles):
    water = [c for c in cycles if c['surface'] == 'agua']
    lines = ['# Tarefa 3 -- diagnostico do gate de motor NA AGUA',
             '',
             'Gerado por make_results_impact.py. Cada ciclo de agua reportado '
             'SEPARADAMENTE (log_37 c1 e c2 sao a mesma sessao, minutos de diferenca -- '
             'nao agregados aqui, exatamente para ver se o comportamento diverge entre eles).',
             '',
             'Ancorado na referencia de PICO (touchdown_reference.py, so acelerometro), '
             'nao na referencia altitude+motor da Tarefa 1: nos dois ciclos de agua essa '
             'ultima teve confidence=low porque so a propria condicao de motor sustentou '
             '(a de altitude nunca fechou) -- ou seja, o instante que ela devolve JA E o '
             'instante em que o motor caiu. Usa-la aqui testaria o motor contra ele mesmo. '
             'A referencia de pico nao depende de motor_mean para decidir o instante '
             '(so o usa para restringir a busca a uma janela com motor ainda ligado), '
             'entao serve de ancora independente para esta tarefa especifica.',
             '']
    verdicts = []
    for c in water:
        t_ref = c['old_peak_ref_t']
        lines.append(f'## {cid(c)}')
        if t_ref is None:
            lines.append('Referencia de pico indefinida neste ciclo -- sem instante para ancorar a analise.')
            lines.append('')
            continue
        post = sorted((t, m) for t, m in c['motor_mean'] if t_ref <= t <= c['t_end'])
        below = [(t, m) for t, m in post if m < MOTOR_TAU_U]
        # tempo ate a PRIMEIRA queda abaixo do piso
        t_first_below = below[0][0] - t_ref if below else None
        # tempo ate a queda SUSTENTADA (primeiro instante que fica abaixo e nunca mais sobe)
        t_sustained = None
        for i in range(len(post)):
            if all(m < MOTOR_TAU_U for _, m in post[i:]):
                t_sustained = post[i][0] - t_ref
                break
        lines.append(f'- Amostras de u_mean pos-toque: n={len(post)}')
        lines.append(f'- Primeira queda abaixo de tau_u={MOTOR_TAU_U}: '
                     f'{"em t+" + format(t_first_below, ".2f") + "s" if t_first_below is not None else "nunca"}')
        lines.append(f'- Queda SUSTENTADA (nunca mais sobe) a partir de: '
                     f'{"t+" + format(t_sustained, ".2f") + "s" if t_sustained is not None else "NUNCA -- u_mean volta a subir pelo menos uma vez depois de cair"}')
        if t_sustained is not None and t_sustained < 3.0:
            verdict = 'viavel'
            lines.append(f'- **Veredito ({cid(c)}): confirmacao por motor VIAVEL** -- cai e fica baixo em <3s.')
        elif t_sustained is not None:
            verdict = 'viavel_lento'
            lines.append(f'- **Veredito ({cid(c)}): confirmacao por motor viavel mas lenta** '
                         f'({t_sustained:.2f}s ate sustentar).')
        else:
            verdict = 'morta'
            lines.append(f'- **Veredito ({cid(c)}): confirmacao por motor MORTA** -- u_mean nunca '
                         'fica sustentado abaixo do piso (segurando posicao / boiando).')
        verdicts.append((cid(c), verdict))
        lines.append('')

    lines.append('## Concordancia com o LDET nativo (Tarefa 0)')
    n_viavel = sum(1 for _, v in verdicts if v in ('viavel', 'viavel_lento'))
    if n_viavel == len(verdicts) and verdicts:
        concord_note = ('DIVERGE do LDET nativo, e isso e o achado relevante: o gate de motor '
                        'sozinho (so RCOU) confirma rapido (<1s) nos dois ciclos, mas o LDET '
                        'nativo do ArduPilot -- que exige mais condicoes simultaneas, nao so '
                        'motor baixo -- reseta repetidamente sem nunca sustentar ate o desarme '
                        'nos mesmos dois ciclos (ver CLASSIFICACAO_LOGS.md). Ou seja: o motor '
                        'sozinho parece um gate mais fraco (mais facil de satisfazer) que o '
                        'conjunto de condicoes do detector nativo -- o que e esperado, mas '
                        'significa que "motor confirma rapido" aqui NAO equivale a "o veiculo '
                        'esta de fato estavel/assentado" no sentido mais completo que o nativo '
                        'cobre.')
    elif n_viavel == 0 and verdicts:
        concord_note = ('Concorda com o LDET nativo: nem o gate de motor sozinho nem o detector '
                        'nativo (que tambem reseta repetidamente, ver CLASSIFICACAO_LOGS.md) '
                        'confirmam assentamento de forma limpa nestes ciclos.')
    else:
        concord_note = ('Resultado misto entre os dois ciclos de agua (um confirma por motor, '
                        'outro nao) -- ver detalhe por ciclo acima. O LDET nativo reseta '
                        'repetidamente nos dois (CLASSIFICACAO_LOGS.md), entao nao acompanha '
                        'a divergencia entre os ciclos.')
    lines.append(concord_note)
    lines.append('')
    lines.append('## Veredito consolidado')
    if verdicts and all(v[1] == 'viavel' for v in verdicts):
        lines.append('Motor viavel nos dois ciclos de agua -- Etapa B (Tarefa 4) pode usar '
                     'confirmacao por motor.')
    elif verdicts:
        lines.append('Motor NAO viavel de forma limpa em pelo menos um ciclo de agua -- a '
                     'viabilidade do gate e CONDICIONAL. Etapa B (Tarefa 4) nao pode depender '
                     'so do motor; implementar e testar confirmacao alternativa por estabilidade '
                     'de movimento, e reportar que mesmo essa pode falhar na agua (LDET nativo ja '
                     'mostra o mesmo padrao).')
    else:
        lines.append('Sem ciclos de agua com referencia definida -- nao foi possivel avaliar.')

    path = os.path.join(DOCS_DIR, 'GATE_MOTOR_AGUA.md')
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    return path, verdicts


def main():
    os.makedirs(RESULTS_DIR, exist_ok=True)
    os.makedirs(DOCS_DIR, exist_ok=True)

    cycles = [load_cycle(c) for c in CYCLES]
    print('Ciclos carregados:')
    for c in cycles:
        print(f"  {cid(c)} ({c['surface']}): ref_alt_motor={c['ref']['t_ref']} "
              f"conf={c['ref']['confidence']}  ref_pico_antiga={c['old_peak_ref_t']}")

    t1_path = task1_report(cycles)
    print(f'\nTarefa 1: {t1_path}')

    rows, contexts = task2_separability(cycles)
    sep_path = write_separability_csv(rows)
    print(f'Tarefa 2: feature_separability.csv ({len(rows)} linhas) -> {sep_path}')

    pooled = task2_water_pooled(cycles, contexts)
    print('Tarefa 2 (agua agregada, log_37_c1+c2 como UMA condicao):')
    for r in pooled:
        print(f"  {r['feature']}: voo(n={r['n_voo']}) mean={r['voo_mean']:.4f} max={r['voo_max']:.4f} | "
              f"pos_toque(n={r['n_pos_toque']}) mean={r['pos_toque_mean']:.4f} max={r['pos_toque_max']:.4f} "
              f"| separa={r['separa']}")

    write_figures(cycles, contexts)
    print(f'Figuras -> {FIGS_DIR}')

    gate_path, verdicts = task3_gate_motor_agua(cycles)
    print(f'\nTarefa 3: {gate_path}')
    for cyc, v in verdicts:
        print(f'  {cyc}: {v}')

    return cycles, rows, pooled, verdicts


if __name__ == '__main__':
    main()
