#!/usr/bin/env python3
"""Gate de regressao da Camada 1 (fsm_maneuver + land_detector + ponte
ArduPilot). Roda N sessoes SITL+ROS2 independentes reusando a orquestracao
de run_validation_batch.py (run_batch), e segmenta ciclos pelas bordas reais
de armed.csv reusando os extratores de analyze_runs.py (nao reimplementa).

FALHA (exit 1) se: (1) alguma sessao nao gerar pasta de dados; (2) algum
ciclo completo (arm->disarm real) ficar sem deteccao de pouso; (3) algum
ciclo mostrar sinal de desarme recusado pelo ArduPilot (pouso detectado mas
armed nunca cai a 0 ate o fim da sessao); (4) a latencia media sair da faixa
1.449 +/- 3*0.076 s (baseline de results/EVIDENCE_MANIFEST.md, N=30 runs/
120 ciclos)."""
import csv
import os
import statistics as stats
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from analyze_runs import detect_time_before, find_touchdown, load_csv, real_arm_disarm_pairs
from run_validation_batch import run_batch

BASELINE_MEAN_S = 1.449
BASELINE_STD_S = 0.076
N_SIGMA = 3
_DISARM_REFUSAL_MARGIN_S = 10.0

LOG_DIR = os.path.expanduser('~/hydrone_ws/scripts/regression_maneuver_logs')
N_RUNS = int(sys.argv[1]) if len(sys.argv) > 1 else 3
SESSION_DURATION_S = int(sys.argv[2]) if len(sys.argv) > 2 else 100


def _load_states(path):
    with open(path) as f:
        r = csv.reader(f)
        next(r)
        return [(float(row[0]), row[1]) for row in r]


def _disarm_refused(states, t_arm, t_end):
    """So conta como recusa de desarme se a propria FSM congelada realmente
    entrou em LAND (ou seja, ja publicou o comando de desarme) dentro dessa
    janela de armado e nunca chegou a DISARMED antes do fim da sessao, com
    folga suficiente para nao confundir com o ultimo ciclo simplesmente
    cortado pelo fim da sessao ainda em TAKEOFF/HOVER (land_detected pode
    ter um blip espurio nessas fases, que a FSM corretamente ignora pois so
    age sobre ele estando em LAND)."""
    in_window = [(t, s) for t, s in states if t_arm <= t <= t_end]
    land_times = [t for t, s in in_window if s == 'LAND']
    if not land_times:
        return False
    t_land = land_times[-1]
    disarmed_after = any(s == 'DISARMED' for t, s in in_window if t > t_land)
    if disarmed_after:
        return False
    return (t_end - t_land) >= _DISARM_REFUSAL_MARGIN_S


def _analyze_run(run_dir):
    odom = load_csv(os.path.join(run_dir, 'odom.csv'), [0, 3, 6])
    armed = load_csv(os.path.join(run_dir, 'armed.csv'), [0, 1])
    land = load_csv(os.path.join(run_dir, 'land_det.csv'), [0, 1])
    states = _load_states(os.path.join(run_dir, 'fsm_transitions.csv'))
    t_end = max((t for t, _ in armed), default=0.0)

    cycles = []
    for t_arm, t_disarm in real_arm_disarm_pairs(armed):
        if t_disarm is None:
            refused = _disarm_refused(states, t_arm, t_end)
            cycles.append({'run': os.path.basename(run_dir), 'complete': False,
                            'latency_s': None, 'disarm_refused': refused})
            continue
        touchdown_t = find_touchdown(odom, t_disarm)
        detect_t = detect_time_before(land, t_disarm)
        latency = (detect_t - touchdown_t) if (touchdown_t and detect_t) else None
        cycles.append({'run': os.path.basename(run_dir), 'complete': True,
                        'latency_s': latency, 'disarm_refused': False})
    return cycles


def main():
    print(f'=== regression_maneuver: {N_RUNS} sessoes SITL independentes, '
          f'{SESSION_DURATION_S}s cada ===')
    batch_results = run_batch(N_RUNS, SESSION_DURATION_S, LOG_DIR)

    all_cycles = []
    failed_sessions = []
    for run_idx, new_dirs in batch_results:
        if not new_dirs:
            failed_sessions.append(run_idx)
            continue
        for run_dir in new_dirs:
            all_cycles.extend(_analyze_run(run_dir))

    complete = [c for c in all_cycles if c['complete']]
    no_detection = [c for c in complete if c['latency_s'] is None]
    refused = [c for c in all_cycles if c['disarm_refused']]
    latencies = [c['latency_s'] for c in complete if c['latency_s'] is not None]

    print(f'\nSessoes sem pasta de dados (falharam): {failed_sessions or "nenhuma"}')
    print(f'Ciclos completos: {len(complete)}  |  Ciclos sem deteccao: {len(no_detection)}  '
          f'|  Desarmes recusados: {len(refused)}\n')

    print(f'{"run":<22} {"latencia_s":>12}')
    print('-' * 35)
    for c in complete:
        val = f'{c["latency_s"]:.3f}' if c['latency_s'] is not None else 'SEM_DETECCAO'
        print(f'{c["run"]:<22} {val:>12}')

    veredito_ok = True
    motivos = []

    if failed_sessions:
        veredito_ok = False
        motivos.append(f'{len(failed_sessions)} sessao(oes) SITL falharam ao gerar dados: '
                        f'{failed_sessions}')

    if no_detection:
        veredito_ok = False
        motivos.append(f'{len(no_detection)} ciclo(s) completo(s) sem deteccao de pouso')

    if refused:
        veredito_ok = False
        motivos.append(f'{len(refused)} ciclo(s) com sinal de desarme recusado pelo ArduPilot')

    if latencies:
        mean = stats.mean(latencies)
        std = stats.pstdev(latencies) if len(latencies) > 1 else 0.0
        lo = BASELINE_MEAN_S - N_SIGMA * BASELINE_STD_S
        hi = BASELINE_MEAN_S + N_SIGMA * BASELINE_STD_S
        print(f'\nLatencia media: {mean:.3f}s (desvio {std:.3f}s, n={len(latencies)})')
        print(f'Faixa aceita (baseline {BASELINE_MEAN_S}+-{N_SIGMA}*{BASELINE_STD_S}): '
              f'[{lo:.3f}, {hi:.3f}]s')
        if not (lo <= mean <= hi):
            veredito_ok = False
            motivos.append(f'latencia media {mean:.3f}s fora da faixa [{lo:.3f}, {hi:.3f}]s')
    else:
        veredito_ok = False
        motivos.append('nenhum ciclo com latencia valida para comparar ao baseline')

    print()
    if veredito_ok:
        print('VEREDITO: PASSOU -- Camada 1 dentro do baseline validado.')
        return 0

    print('VEREDITO: FALHOU')
    for m in motivos:
        print(f'  - {m}')
    return 1


if __name__ == '__main__':
    sys.exit(main())
