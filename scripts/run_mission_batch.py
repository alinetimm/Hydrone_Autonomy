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
    path = os.path.join(run_dir, 'mission_transitions.csv')
    if not os.path.isfile(path):
        return None
    with open(path) as f:
        rows = list(csv.reader(f))
    if len(rows) <= 1:
        return {'transitions': 0, 'final_state': None, 'aborted': False}
    body = rows[1:]
    final_state = body[-1][2]  # to_state
    aborted = any(row[2] == 'ABORT' for row in body)
    return {'transitions': len(body), 'final_state': final_state, 'aborted': aborted}


def main():
    print(f'=== run_mission_batch: {N_RUNS} sessoes SITL independentes, '
          f'{SESSION_DURATION_S}s cada ===')
    batch_results = run_batch(N_RUNS, SESSION_DURATION_S, LOG_DIR, launch_file=_LAUNCH_FILE)

    print(f'\n{"run":<22} {"transicoes":>10} {"final_state":>14} {"abortou":>8}')
    print('-' * 58)
    n_ok = 0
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
            ok = (not summary['aborted']) and summary['final_state'] == 'IDLE'
            n_ok += int(ok)
            print(f'{name:<22} {summary["transitions"]:>10} '
                  f'{str(summary["final_state"]):>14} {str(summary["aborted"]):>8}')

    print(f'\n{n_ok}/{N_RUNS} sessoes completaram a missao sem ABORT.')


if __name__ == '__main__':
    main()
