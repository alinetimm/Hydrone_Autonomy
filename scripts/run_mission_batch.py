"""Orquestra N sessoes independentes de SITL + ROS2 para a missao completa
(Camada 1 + Camada 2, Marco A). Derivado de run_validation_batch.py: reusa
a mesma logica de subir/derrubar SITL (run_batch), so troca o launch file
para mission_sitl.launch.py e resume, ao final, o conteudo de
mission_transitions.csv de cada sessao (transicoes da FSM de missao e
veredito de conclusao)."""
import csv
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from run_validation_batch import run_batch

LOG_DIR = os.path.expanduser('~/hydrone_ws/scripts/mission_batch_logs')
N_RUNS = int(sys.argv[1]) if len(sys.argv) > 1 else 3
SESSION_DURATION_S = int(sys.argv[2]) if len(sys.argv) > 2 else 120

_LAUNCH_FILE = 'mission_sitl.launch.py'


def _summarize_mission(run_dir):
    """auto_start=True faz a missao reciclar (IDLE->...->IDLE->...), igual
    ao ciclo continuo da Camada 1 -- por isso o veredito por sessao conta
    ciclos completos (DISARM->IDLE) e abortos, em vez de exigir que a sessao
    happen to termine exatamente em IDLE (o ultimo ciclo quase sempre fica
    cortado pelo fim da janela da sessao, o que e esperado, nao uma falha)."""
    path = os.path.join(run_dir, 'mission_transitions.csv')
    if not os.path.isfile(path):
        return None
    with open(path) as f:
        rows = list(csv.reader(f))
    if len(rows) <= 1:
        return {'transitions': 0, 'complete_cycles': 0, 'aborts': 0}
    body = rows[1:]
    complete_cycles = sum(1 for row in body if row[2] == 'DISARM' and row[3] == 'IDLE')
    aborts = sum(1 for row in body if row[3] == 'ABORT')
    return {'transitions': len(body), 'complete_cycles': complete_cycles, 'aborts': aborts}


def main():
    print(f'=== run_mission_batch: {N_RUNS} sessoes SITL independentes, '
          f'{SESSION_DURATION_S}s cada ===')
    batch_results = run_batch(N_RUNS, SESSION_DURATION_S, LOG_DIR, launch_file=_LAUNCH_FILE)

    print(f'\n{"run":<22} {"transicoes":>10} {"ciclos_ok":>10} {"aborts":>7}')
    print('-' * 53)
    total_cycles = total_aborts = 0
    n_sessions_ok = 0
    for run_idx, new_dirs in batch_results:
        if not new_dirs:
            print(f'{"(sessao " + str(run_idx) + ")":<22} {"FALHOU (sem dados)":>10}')
            continue
        for run_dir in new_dirs:
            summary = _summarize_mission(run_dir)
            name = os.path.basename(run_dir)
            if summary is None:
                print(f'{name:<22} {"SEM mission_transitions.csv":>10}')
                continue
            total_cycles += summary['complete_cycles']
            total_aborts += summary['aborts']
            n_sessions_ok += int(summary['aborts'] == 0 and summary['complete_cycles'] > 0)
            print(f'{name:<22} {summary["transitions"]:>10} '
                  f'{summary["complete_cycles"]:>10} {summary["aborts"]:>7}')

    print(f'\n{n_sessions_ok}/{N_RUNS} sessoes sem ABORT (>=1 ciclo completo).')
    print(f'{total_cycles} ciclos de missao completos no total, {total_aborts} aborts.')


if __name__ == '__main__':
    main()
