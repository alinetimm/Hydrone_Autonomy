#!/usr/bin/env python3
"""Prova que replay_detector.py reproduz land_detector.py (congelado) antes
de aplicar o harness a dado real. Roda a simulacao sobre imu.csv/
motor_out.csv/armed.csv de uma sessao SITL real e compara as bordas de
subida (False->True) contra land_det.csv -- a saida real do no congelado
na mesma sessao. Criterio: cada borda replayada casa com a borda real mais
proxima dentro de 1 amostra (EVAL_PERIOD_S = 0.05s)."""
import csv
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from replay_detector import EVAL_PERIOD_S, rising_edges, simulate


def load_csv(path, cols):
    with open(path) as f:
        r = csv.reader(f)
        next(r)
        return [tuple(float(row[c]) for c in cols) for row in r]


def main(run_dir):
    imu = load_csv(os.path.join(run_dir, 'imu.csv'), [0, 3])       # t, az
    motor = load_csv(os.path.join(run_dir, 'motor_out.csv'), [0, 1, 2, 3, 4])
    motor_mean = [(t, (m1 + m2 + m3 + m4) / 4.0) for t, m1, m2, m3, m4 in motor]
    armed = load_csv(os.path.join(run_dir, 'armed.csv'), [0, 1])
    armed_bool = [(t, bool(v)) for t, v in armed]
    land_real = load_csv(os.path.join(run_dir, 'land_det.csv'), [0, 1])
    land_real_bool = [(t, bool(v)) for t, v in land_real]

    # Calibra a fase do tick a partir do proprio land_det.csv: e o unico
    # registro direto dos instantes reais de avaliacao de _avaliar() (o
    # timer de 0.05s publica a cada tick, mudando ou nao o valor) -- usar o
    # primeiro timestamp de IMU/motor/armed como t_start e so uma
    # aproximacao e pode desalinhar a fase em ate meio tick.
    t_start = land_real_bool[0][0] if land_real_bool else None
    replayed = simulate(imu, motor_mean, armed_bool, t_start=t_start)
    replayed_edges = rising_edges([(t, d) for t, _, d in replayed])
    real_edges = rising_edges(land_real_bool)

    print(f'run: {os.path.basename(run_dir)}')
    print(f'real land_detected rising edges (n={len(real_edges)}): '
          f'{[f"{t:.3f}" for t in real_edges]}')
    print(f'replayed rising edges (n={len(replayed_edges)}): '
          f'{[f"{t:.3f}" for t in replayed_edges]}')

    if len(real_edges) != len(replayed_edges):
        print(f'\nFALHOU: numero de deteccoes diferente '
              f'(real={len(real_edges)}, replay={len(replayed_edges)})')
        return 1

    max_diff = 0.0
    for t_real, t_replay in zip(real_edges, replayed_edges):
        diff = abs(t_real - t_replay)
        max_diff = max(max_diff, diff)
        print(f'  real={t_real:.3f} replay={t_replay:.3f} diff={diff:.4f}s')

    tol = EVAL_PERIOD_S
    if max_diff <= tol:
        print(f'\nPASSOU: maior desvio {max_diff:.4f}s <= 1 amostra ({tol}s)')
        return 0
    print(f'\nFALHOU: maior desvio {max_diff:.4f}s > 1 amostra ({tol}s)')
    return 1


if __name__ == '__main__':
    run_dir = sys.argv[1] if len(sys.argv) > 1 else None
    if not run_dir:
        print('uso: prove_equivalence.py <run_dir>', file=sys.stderr)
        sys.exit(2)
    sys.exit(main(run_dir))
