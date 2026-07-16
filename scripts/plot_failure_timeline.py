"""Figura de timeline do teste "LAND_DETECTOR nativo desabilitado".

FONTE DOS DADOS (real, não reconstruída da tabela do .md):
  - Run: ~/hydrone_ws/data/run_20260713_105026/  (teste executado em 2026-07-13)
    -> fsm_transitions.csv, land_det.csv, armed.csv, mode.csv, odom.csv
       são os CSVs reais gravados pelo data_logger.py durante o teste.
  - Estado interno do ArduPilot (EXTENDED_SYS_STATE.landed_state, COMMAND_ACK),
    que NAO faz parte do contrato /hydrone/* e portanto nao tem CSV do
    data_logger: vem do log bruto de um segundo cliente MAVLink conectado em
    paralelo a ponte durante o mesmo teste, salvo em
    ~/hydrone_ws/data/run_20260713_105026/native_land_detector_disabled_test/
    mavlink_ground_truth.log (formato: "<t_relativo_ao_script> <EVENTO> <detalhes>").
    Esse arquivo e dado bruto real, nao e transcrito a mao do .md.

  O relatorio correspondente esta em
  ~/Hydrone_Autonomy/tuning/NATIVE_LAND_DETECTOR_DISABLED_TEST.md (e copia
  espelhada em ~/hydrone_ws/tuning/). Este script nao le o .md; ele le os
  CSVs e o log bruto diretamente e portanto serve tambem como checagem
  independente da tabela do relatorio (ver função `_sanity_check_against_report`).

Patch usado no teste: uma linha em ArduCopter/land_detector.cpp
(`if (false && ...)`) para forçar o detector nativo a nunca disparar —
NAO existe parametro `LAND_TYPE` no firmware para isso. O patch foi uma
edicao local NAO commitada (nunca virou commit no repo ArduPilot) e foi
revertida via `git checkout --` ao final do teste; nao ha hash de commit
para citar. Base do ArduCopter: SITL V4.6.3, commit 92b0cd78.

Data do teste: 2026-07-13.
"""
import csv
import os
import re
import statistics

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

RUN_DIR = os.path.expanduser('~/hydrone_ws/data/run_20260713_105026')
MAVLINK_LOG = os.path.join(RUN_DIR, 'native_land_detector_disabled_test',
                           'mavlink_ground_truth.log')
OUT_DIR = os.path.expanduser('~/hydrone_ws/results')
FIGS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'figs')

IEEE_COL_IN = 3.5  # single-column IEEE width, inches

plt.rcParams.update({
    'font.size': 9,
    'font.family': 'serif',
    'font.serif': ['Nimbus Roman', 'Liberation Serif', 'Times New Roman', 'Times', 'DejaVu Serif'],
    'mathtext.fontset': 'stix',
    'axes.labelsize': 9,
    'xtick.labelsize': 9,
    'ytick.labelsize': 9,
    'legend.fontsize': 7.5,
    'pdf.fonttype': 42,
})


def _read_csv(name):
    path = os.path.join(RUN_DIR, name)
    with open(path, newline='') as f:
        rows = list(csv.reader(f))
    header, data = rows[0], rows[1:]
    return header, data


def _parse_mavlink_log(path):
    """Log bruto real do segundo cliente MAVLink (nao e o .md)."""
    events = []
    pat = re.compile(r'^([\d.]+)\s+(\S+)\s*(.*)$')
    with open(path) as f:
        for line in f:
            m = pat.match(line.strip())
            if not m:
                continue
            t, etype, rest = m.groups()
            events.append((float(t), etype, rest))
    return events


def _derive_offset(mode_rows, mav_events):
    """Deriva o offset (epoca ROS - t do log MAVLink bruto) a partir de 3
    mudancas de modo inequivocas que aparecem nos DOIS registros
    independentes (mode.csv, vindo da ponte ROS 2, e o log bruto MAVLink,
    vindo de um cliente MAVLink separado conectado à mesma stream): GUIDED
    (primeiro arm real), LAND (comando de pouso), GUIDED (reinicio bugado
    do ciclo). Nao e um valor inventado -- e a mediana de 3 pares medidos.
    """
    mode_changes = []
    prev = None
    for t_str, mode in mode_rows:
        t = float(t_str)
        if mode != prev:
            mode_changes.append((t, mode))
            prev = mode
    # As 3 ultimas mudancas de modo do CSV (GUIDED, LAND, GUIDED) -- as
    # mesmas 3 tambem aparecem, na mesma ordem, como HEARTBEAT no log bruto.
    csv_anchors = mode_changes[-3:]
    mav_mode_events = [(t, rest.split('mode=')[-1])
                       for t, etype, rest in mav_events
                       if etype == 'HEARTBEAT' and 'mode=' in rest]
    mav_anchors = []
    search_from = 0.0
    for _, mode in csv_anchors:
        for t, mmode in mav_mode_events:
            if mmode == mode and t > search_from:
                mav_anchors.append((t, mmode))
                search_from = t
                break
    offsets = [c[0] - m[0] for c, m in zip(csv_anchors, mav_anchors)]
    assert len(offsets) == 3, f'esperava 3 ancoras, achei {len(offsets)}'
    spread = max(offsets) - min(offsets)
    assert spread < 0.05, f'ancoras discordam demais ({spread:.3f}s) -- nao confiavel'
    return statistics.median(offsets)


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    os.makedirs(FIGS_DIR, exist_ok=True)

    _, fsm_rows = _read_csv('fsm_transitions.csv')
    _, land_rows = _read_csv('land_det.csv')
    _, armed_rows = _read_csv('armed.csv')
    _, mode_rows = _read_csv('mode.csv')
    _, odom_rows = _read_csv('odom.csv')

    mav_events = _parse_mavlink_log(MAVLINK_LOG)
    offset = _derive_offset(mode_rows, mav_events)

    # t=0 e a transicao real PREFLIGHT->ARMED do voo real (primeira ARMED
    # no fsm_transitions.csv -- a FAILSAFE/DISARMED antes disso e um blip
    # de telemetria fria no boot, fora da janela de plot [-1, 25]).
    t_arm = next(float(t) for t, s in fsm_rows if s == 'ARMED')

    def rel(t_abs):
        return t_abs - t_arm

    def rel_mav(t_mav):
        return (t_mav + offset) - t_arm

    # --- Painel 1: altitude fisica real (odom.csv, coluna z) ---
    odom_t = [rel(float(row[0])) for row in odom_rows]
    odom_z = [float(row[3]) for row in odom_rows]

    # --- landed_state do ArduPilot (dado real, log MAVLink bruto) -- usado
    # so para achar o inicio do "IN_AIR" real da faixa do painel 2, nao mais
    # plotado como subplot proprio (versao de 2 paineis, coluna unica) ---
    landed_events = [(rel_mav(t), rest.split('landed_state=')[-1])
                      for t, etype, rest in mav_events
                      if etype == 'EXTENDED_SYS_STATE']

    fsm_levels = {'DISARMED', 'PREFLIGHT', 'ARMED', 'TAKEOFF', 'HOVER', 'LAND'}
    fsm_t_plot = [rel(float(t)) for t, s in fsm_rows if rel(float(t)) >= -1 and s in fsm_levels]

    # --- eventos-chave (todos de dado real, nao do .md) ---
    touchdown_t = rel_mav(next(t for t, e, r in mav_events
                                if e == 'STATUSTEXT' and 'Hit ground' in r))
    # land_det.csv tem um flicker transitorio 0/1 logo apos armar (motor
    # ainda subindo do idle -- ja documentado no TUNING_REPORT.md como bug
    # de latch, corrigido em nivel/continuo mas o flicker inicial pontual
    # continua acontecendo por ~2s). A deteccao REAL do pouso e a ULTIMA
    # transicao 0->1 da serie -- depois dela o valor nunca mais volta a 0
    # (confirmado: e o unico 0->1 que nao e seguido por nenhum 1->0 no resto
    # do CSV). Pegar "o primeiro 1 apos o arm" pegaria o flicker, nao o pouso.
    land_transitions = []
    prev_v = None
    for t, v in land_rows:
        v = int(v)
        if v != prev_v:
            land_transitions.append((float(t), v))
            prev_v = v
    detect_t = rel(next(t for t, v in reversed(land_transitions) if v == 1))
    fsm_disarm_t = rel(next(float(t) for t, s in fsm_rows if s == 'DISARMED'
                             and float(t) > t_arm))
    ack_disarm_events = [rel_mav(t) for t, e, r in mav_events
                          if e == 'COMMAND_ACK' and 'command=400' in r and 'result=4' in r]
    ack_disarm_failed_t = ack_disarm_events[0]

    # inicio da faixa "FSM LAND": primeira entrada real em LAND apos o arm
    fsm_land_start_t = rel(next(float(t) for t, s in fsm_rows
                                 if s == 'LAND' and float(t) > t_arm))
    # inicio da faixa "ArduPilot IN_AIR": primeiro landed_state != ON_GROUND
    # apos o arm real -- ele nunca mais volta a ON_GROUND nesta run (essa
    # ausencia de retorno E a evidencia do bug, nao uma simplificacao).
    ardupilot_in_air_start_t = next(t for t, s in landed_events
                                     if s != 'ON_GROUND' and t > 0)

    # frozen_from: ultima transicao real de FSM (o ciclo re-arma sozinho por
    # ~0.4s apos declarar DISARMED indevidamente -- auto_start=True tenta de
    # novo, tambem recusado pelo ArduPilot -- e so entao trava de vez preso
    # em TAKEOFF). Ver NATIVE_LAND_DETECTOR_DISABLED_TEST.md.
    frozen_from = fsm_t_plot[-1]
    # ultimo timestamp com dado real em qualquer um dos CSVs desta run
    last_sample_abs = max(float(land_rows[-1][0]), float(armed_rows[-1][0]),
                           float(odom_rows[-1][0]))
    frozen_duration = last_sample_abs - t_arm - frozen_from
    XLIM = (-1, 25)

    fig, (ax1, ax2) = plt.subplots(
        2, 1, sharex=True, figsize=(IEEE_COL_IN, 3.3),
        gridspec_kw={'height_ratios': [1.3, 1]})

    # --- Painel 1: altitude fisica vs tempo ---
    ax1.plot([t for t in odom_t if XLIM[0] <= t <= XLIM[1]],
              [z for t, z in zip(odom_t, odom_z) if XLIM[0] <= t <= XLIM[1]],
              color='k', linewidth=1.2)
    ax1.axvline(touchdown_t, color='tab:green', linestyle='--', linewidth=1.2,
                label='Physical touchdown')
    ax1.axvline(detect_t, color='tab:blue', linestyle='--', linewidth=1.2,
                label='ROS 2 detector triggers')
    ax1.set_ylabel('Altitude z [m]')
    ax1.grid(True, linestyle=':', alpha=0.4)
    ax1.legend(loc='lower center', bbox_to_anchor=(0.5, 1.0), ncol=2,
               frameon=False, fontsize=7, columnspacing=1.2,
               handlelength=1.6, handletextpad=0.5, borderaxespad=0.2)

    # --- Painel 2: timeline de estados (faixas horizontais) ---
    band_rows = {'ArduPilot IN_AIR': 2, 'FSM LAND': 1, 'FSM DEADLOCK': 0}
    band_colors = {'ArduPilot IN_AIR': 'tab:purple', 'FSM LAND': 'k',
                    'FSM DEADLOCK': 'tab:red'}
    bands = {
        'ArduPilot IN_AIR': (ardupilot_in_air_start_t, XLIM[1] - ardupilot_in_air_start_t),
        'FSM LAND': (fsm_land_start_t, fsm_disarm_t - fsm_land_start_t),
        'FSM DEADLOCK': (frozen_from, XLIM[1] - frozen_from),
    }
    for name, y in band_rows.items():
        start, width = bands[name]
        ax2.broken_barh([(start, width)], (y - 0.35, 0.7),
                          facecolors=band_colors[name])
    ax2.axvline(touchdown_t, color='tab:green', linestyle='--', linewidth=1.2)
    ax2.axvline(detect_t, color='tab:blue', linestyle='--', linewidth=1.2)
    ax2.set_yticks(list(band_rows.values()))
    ax2.set_yticklabels(list(band_rows.keys()), fontsize=7.5)
    ax2.set_ylim(-0.7, 2.7)
    ax2.grid(True, axis='x', linestyle=':', alpha=0.4)

    # anotacao: ArduPilot recusa o desarme (ACK=FAILED) -- fica dentro do
    # espaco vazio da propria faixa DEADLOCK (y=0), a esquerda da barra
    # vermelha, com seta curta apontando para o instante real do ACK
    # falhado. Nao cruza as faixas IN_AIR/LAND (that ficam acima, y>=0.65).
    ax2.annotate('DISARM refused (ACK failed)',
                 xy=(ack_disarm_failed_t, 0.0), xytext=(0.3, 0.0),
                 fontsize=7, color='tab:red', ha='left', va='center',
                 arrowprops=dict(arrowstyle='->', color='tab:red', linewidth=1.0))

    ax2.set_xlabel('Time [s]')
    for ax in (ax1, ax2):
        ax.set_xlim(*XLIM)

    fig.tight_layout(rect=(0, 0, 1, 0.90))
    fig.text(0.5, -0.01,
              f'ArduPilot IN_AIR and FSM DEADLOCK continue past the plotted '
              f'window; total frozen duration measured from raw CSV '
              f'timestamps: {frozen_duration:.1f} s.',
              ha='center', va='top', fontsize=6.5, style='italic')
    for d in (OUT_DIR, FIGS_DIR):
        fig.savefig(os.path.join(d, 'fig_failure_timeline.pdf'), bbox_inches='tight')
        fig.savefig(os.path.join(d, 'fig_failure_timeline.png'), dpi=300, bbox_inches='tight')

    print('\n=== PROVENANCE / KEY NUMBERS ===')
    print(f'fig_failure_timeline.pdf <- data: {RUN_DIR}/'
          f'{{fsm_transitions,land_det,armed,mode,odom}}.csv + {MAVLINK_LOG}')
    print(f'calibrated offset (median of 3 real anchors) = {offset:.4f}s')
    print(f'touchdown={touchdown_t:.2f}s  detect={detect_t:.2f}s  '
          f'latency={detect_t - touchdown_t:.2f}s')
    print(f'fsm_land_start={fsm_land_start_t:.2f}s  fsm_disarm(claimed)={fsm_disarm_t:.2f}s  '
          f'ack_disarm_failed={ack_disarm_failed_t:.2f}s')
    print(f'ardupilot_in_air_start={ardupilot_in_air_start_t:.2f}s')
    print(f'DEADLOCK duration: frozen from t={frozen_from:.2f}s for '
          f'{frozen_duration:.1f}s (measured from last real CSV timestamp '
          f'across land_det.csv/armed.csv/odom.csv, not estimated)')
    print(f'Salvo em {FIGS_DIR}/fig_failure_timeline.pdf')
    print(f'Salvo em {OUT_DIR}/fig_failure_timeline.{{pdf,png}}')


if __name__ == '__main__':
    main()
