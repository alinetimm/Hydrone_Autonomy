#!/usr/bin/env python3
"""Tarefa 1 da expansao do dataset: inventario de ciclos arme->desarme dos
11 logs novos da Pixhawk aerea (log_30..log_40, dado canonico em
data/logs/), com o filtro de voo real (dur>=8s E excursao_baro>=5m) e a
referencia de toque altitude+motor (touchdown_ref_altmotor.py, ja usada e
congelada em espirito no Teste Inicial original -- reusada aqui, nao
reimplementada) nos ciclos que passam o filtro.

Harness de leitura reusado sem alteracao: extract_bin_log.py
(arm_disarm_cycles para segmentar, extract para os canais). Nenhum numero
escrito a mao -- toda duracao/excursao/referencia vem do proprio log.

log_37 e log_38 estao no mesmo lote numerico (30..40) e passam pelo MESMO
pipeline sem excecao -- servem de sanidade porque ja tem veredito conhecido
do Teste Inicial original (CLASSIFICACAO_LOGS.md), nao porque sao tratados
diferente aqui."""
import csv
import os
import statistics as stats
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from extract_bin_log import N_MOTORS, arm_disarm_cycles, extract
from touchdown_ref_altmotor import find_touchdown_ref_altmotor

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DATA_LOGS_DIR = os.path.join(REPO_ROOT, 'data', 'logs')
RESULTS_DIR = os.path.join(REPO_ROOT, 'results', 'teste_inicial')

LOG_IDS = list(range(30, 41))  # log_30 .. log_40 (11 arquivos; log_37/38 ja
                                # conhecidos do Teste Inicial, incluidos aqui
                                # como sanidade -- ver docstring do modulo)

DUR_MIN_S = 8.0
EXCURSAO_BARO_MIN_M = 5.0


def _log_path(log_id):
    return os.path.join(DATA_LOGS_DIR, f'log_{log_id}_UnknownDate.bin')


def _fs_hz(imu_acc_cycle):
    ts = sorted(t for t, *_ in imu_acc_cycle)
    if len(ts) < 3:
        return None
    dts = [ts[i + 1] - ts[i] for i in range(len(ts) - 1)]
    dt_med = stats.median(dts)
    return 1.0 / dt_med if dt_med > 0 else None


def _excursao_baro(baro, t_arm, t_disarm):
    vals = [a for t, a in baro if t_arm <= t <= t_disarm]
    if len(vals) < 2:
        return None
    return max(vals) - min(vals)


def build_inventario():
    rows = []
    for log_id in LOG_IDS:
        path = _log_path(log_id)
        data = extract(path, n_motors=N_MOTORS)
        cycles = arm_disarm_cycles(data['armed'])

        for idx, (t_arm, t_disarm) in enumerate(cycles):
            ciclo_idx = f'c{idx + 1}'
            row = {
                'log_id': f'log_{log_id}', 'ciclo_idx': ciclo_idx,
                't_arme': t_arm, 't_disarme': t_disarm,
                'dur_s': '', 'excursao_baro_m': '', 'fs_hz': '',
                'eh_voo_real': False, 't_touchdown_ref': '', 'ref_confianca': '',
                'motivo_descarte': '', 'log_path': path,
            }

            if t_disarm is None:
                row['motivo_descarte'] = 'sem_desarme_no_log (ciclo aberto, log truncado antes do desarme)'
                rows.append(row)
                continue

            dur_s = t_disarm - t_arm
            exc = _excursao_baro(data['baro'], t_arm, t_disarm)
            imu_cycle = [x for x in data['imu_acc'] if t_arm <= x[0] <= t_disarm]
            fs = _fs_hz(imu_cycle)

            row['dur_s'] = dur_s
            row['excursao_baro_m'] = exc if exc is not None else ''
            row['fs_hz'] = fs if fs is not None else ''

            motivos = []
            if dur_s < DUR_MIN_S:
                motivos.append(f'dur_s={dur_s:.2f}<{DUR_MIN_S}')
            if exc is None:
                motivos.append('excursao_baro indefinida (poucas amostras de BARO no ciclo)')
            elif exc < EXCURSAO_BARO_MIN_M:
                motivos.append(f'excursao_baro_m={exc:.2f}<{EXCURSAO_BARO_MIN_M}')

            eh_voo_real = not motivos
            row['eh_voo_real'] = eh_voo_real
            row['motivo_descarte'] = '; '.join(motivos)

            if eh_voo_real:
                ref = find_touchdown_ref_altmotor(data['climb_rate'], data['motor_mean'], t_arm, t_disarm)
                row['t_touchdown_ref'] = ref['t_ref'] if ref['t_ref'] is not None else ''
                row['ref_confianca'] = ref['confidence']
                if ref['t_ref'] is None:
                    row['motivo_descarte'] = f"voo_real mas touchdown_ref indefinido ({ref['note']})"

            rows.append(row)
    return rows


def write_csv(rows):
    path = os.path.join(RESULTS_DIR, 'inventario_ciclos.csv')
    header = ['log_id', 'ciclo_idx', 't_arme', 't_disarme', 'dur_s', 'excursao_baro_m',
              'fs_hz', 'eh_voo_real', 't_touchdown_ref', 'ref_confianca',
              'motivo_descarte', 'log_path']
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=header)
        w.writeheader()
        for r in rows:
            w.writerow(r)
    return path


def main():
    os.makedirs(RESULTS_DIR, exist_ok=True)
    rows = build_inventario()
    path = write_csv(rows)

    n_total = len(rows)
    voo_real = [r for r in rows if r['eh_voo_real']]
    print(f'inventario_ciclos.csv ({n_total} ciclos, {len(voo_real)} voo_real) -> {path}\n')

    by_log = {}
    for r in rows:
        by_log.setdefault(r['log_id'], []).append(r)
    for log_id in sorted(by_log, key=lambda s: int(s.split('_')[1])):
        rs = by_log[log_id]
        n_vr = sum(1 for r in rs if r['eh_voo_real'])
        print(f'{log_id}: {len(rs)} ciclos, {n_vr} voo_real')
        for r in rs:
            if r['eh_voo_real']:
                print(f"    {r['ciclo_idx']}: dur={r['dur_s']:.2f}s exc_baro={r['excursao_baro_m']:.2f}m "
                      f"t_ref={r['t_touchdown_ref']} conf={r['ref_confianca']}")
    return rows


if __name__ == '__main__':
    main()
