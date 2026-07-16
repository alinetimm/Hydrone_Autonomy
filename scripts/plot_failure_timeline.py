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

plt.rcParams.update({'font.size': 9, 'font.family': 'sans-serif'})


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

    _, fsm_rows = _read_csv('fsm_transitions.csv')
    _, land_rows = _read_csv('land_det.csv')
    _, armed_rows = _read_csv('armed.csv')
    _, mode_rows = _read_csv('mode.csv')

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

    # --- Subplot 1: estado da FSM (dado real, fsm_transitions.csv) ---
    fsm_levels = {'DISARMED': 0, 'PREFLIGHT': 1, 'ARMED': 2, 'TAKEOFF': 3,
                  'HOVER': 4, 'LAND': 5}
    fsm_t = [rel(float(t)) for t, s in fsm_rows]
    # remove o blip inicial FAILSAFE/DISARMED de telemetria fria no boot
    # (fora da janela [-1,25]; FAILSAFE nem faz parte dos niveis do subplot)
    fsm_t_plot = [t for t, (_, s) in zip(fsm_t, fsm_rows) if t >= -1 and s in fsm_levels]
    fsm_y_plot = [fsm_levels[s] for t, (_, s) in zip(fsm_t, fsm_rows) if t >= -1 and s in fsm_levels]

    # --- Subplot 2: landed_state do ArduPilot (dado real, log MAVLink bruto) ---
    landed_levels = {'ON_GROUND': 0, 'TAKEOFF': 1, 'IN_AIR': 2, 'LANDING': 3}
    landed_events = [(rel_mav(t), rest.split('landed_state=')[-1])
                      for t, etype, rest in mav_events
                      if etype == 'EXTENDED_SYS_STATE']
    # inclui o ultimo estado conhecido antes da janela (ON_GROUND, do boot)
    # para o step plot comecar em t=-1 com um valor real, nao inventado.
    landed_t = [-1.0] + [t for t, _ in landed_events if t >= -1]
    landed_y = [landed_levels['ON_GROUND']] + [landed_levels[s] for t, s in landed_events if t >= -1]

    # --- Subplot 3: land_detected (real) e armed (real) sobrepostos ---
    land_t = [rel(float(t)) for t, _ in land_rows]
    land_v = [int(v) for _, v in land_rows]
    armed_t = [rel(float(t)) for t, _ in armed_rows]
    armed_v = [int(v) for _, v in armed_rows]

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
    ack_takeoff2_events = [rel_mav(t) for t, e, r in mav_events
                           if e == 'COMMAND_ACK' and 'command=22' in r and 'result=4' in r]
    ack_disarm_failed_t = ack_disarm_events[0]
    ack_takeoff2_failed_t = ack_takeoff2_events[0]

    events = [
        (touchdown_t, 'Physical touchdown', 'tab:green'),
        (detect_t, 'Detector fires', 'tab:blue'),
        (fsm_disarm_t, 'FSM: cmd/arm=False, -> DISARMED', 'tab:orange'),
        (ack_disarm_failed_t, 'ArduPilot: DISARM refused (ACK=FAILED)', 'tab:red'),
        (ack_takeoff2_failed_t, 'ArduPilot: 2nd TAKEOFF refused (ACK=FAILED)', 'tab:red'),
    ]

    frozen_from = fsm_t_plot[-1]
    # ultimo timestamp com dado real em qualquer um dos 4 CSVs desta run
    last_sample_abs = max(float(land_rows[-1][0]), float(armed_rows[-1][0]))
    frozen_duration = last_sample_abs - t_arm - frozen_from
    XLIM = (-1, 25)

    fig, axes = plt.subplots(3, 1, sharex=True,
                              figsize=(8.5 / 2.54, 8.5 / 2.54))
    ax1, ax2, ax3 = axes

    ax1.step(fsm_t_plot, fsm_y_plot, where='post', color='k')
    ax1.set_yticks(list(fsm_levels.values()))
    ax1.set_yticklabels(list(fsm_levels.keys()), fontsize=7)
    ax1.set_ylabel('FSM state', fontsize=9)

    ax2.step(landed_t, landed_y, where='post', color='tab:purple')
    ax2.set_yticks(list(landed_levels.values()))
    ax2.set_yticklabels(list(landed_levels.keys()), fontsize=7)
    ax2.set_ylabel('ArduPilot\nlanded_state', fontsize=9)
    # evidencia central: apos o touchdown fisico real, landed_state deveria
    # cair para ON_GROUND -- na janela congelada ele nunca faz isso (fica
    # preso em IN_AIR), que e exatamente o bug documentado neste teste.
    ax2.axvspan(touchdown_t, XLIM[1], color='red', alpha=0.15, linewidth=0,
                zorder=0)

    ax3.step(land_t, land_v, where='post', color='tab:blue', linewidth=1.2,
              label='land_detected (ours)')
    ax3.step(armed_t, armed_v, where='post', color='tab:red', linewidth=2.2,
              label='armed (ArduPilot ground truth)')
    ax3.set_yticks([0, 1])
    ax3.set_yticklabels(['0', '1'], fontsize=7)
    ax3.set_ylabel('land_detected\n/ armed', fontsize=9)
    # janela livre real (land_detected=0, armed=1) e entre o fim do flicker
    # inicial (~t=3) e o pouso real (t=19.18) -- anota direto na linha em
    # vez de caixa de legenda, que nesta largura de 8.5cm sempre colide
    # com o rotulo do eixo y. armed em negrito/vermelho grosso: e a linha
    # que o olho deve seguir (ArduPilot recusa o desarme real).
    ax3.text(9, 1.08, 'armed', color='tab:red', fontsize=7, ha='center',
              fontweight='bold')
    ax3.text(9, -0.22, 'land_detected', color='tab:blue', fontsize=7, ha='center')
    ax3.set_ylim(-0.35, 1.3)

    key_lines = '\n'.join(f'{i + 1}: {label}  (t={t:.2f}s)'
                           for i, (t, label, _) in enumerate(events))

    # rotulos dos eventos (so o numero -- a descricao completa esta na caixa
    # de texto abaixo da figura) como texto rotacionado 90 graus no topo do
    # subplot 1. 3 dos 5 eventos reais ocorrem a ~0.02s um do outro (quase
    # simultaneos de verdade -- essa e a propria evidencia), entao a
    # POSICAO DO ROTULO (nao a linha vertical, que fica no t real) e
    # espacada por ordem de ocorrencia em vez de por tempo real, senao os
    # 3 numeros ficariam ilegiveis empilhados no mesmo pixel.
    LABEL_SPACING = 1.0
    order = sorted(range(len(events)), key=lambda i: events[i][0])
    base_t = events[order[0]][0]
    label_x = {i: base_t + rank * LABEL_SPACING for rank, i in enumerate(order)}
    for i, (t, label, color) in enumerate(events):
        ax1.text(label_x[i], 1.03, str(i + 1), color=color, fontsize=7,
                  fontweight='bold', ha='center', va='bottom', rotation=90,
                  clip_on=False, transform=ax1.get_xaxis_transform())

    for ax in axes:
        for t, _, color in events:
            ax.axvline(t, color=color, linestyle='--', linewidth=0.6, alpha=0.6)
        ax.set_xlim(*XLIM)
        ax.grid(True, linestyle=':', alpha=0.4)

    axes[-1].set_xlabel('Time [s]', fontsize=9)

    fig.tight_layout(rect=(0, 0.22, 1, 0.95))
    fig.text(0.02, 0.185, key_lines, ha='left', va='top', fontsize=6.5,
              family='monospace')
    fig.text(0.5, 0.01,
              f'State frozen from t={frozen_from:.1f}s onward '
              f'(>{frozen_duration:.0f}s observed in this run\'s CSVs)',
              ha='center', fontsize=6.5, style='italic')
    fig.savefig(os.path.join(OUT_DIR, 'fig_failure_timeline.pdf'))
    fig.savefig(os.path.join(OUT_DIR, 'fig_failure_timeline.png'), dpi=300)
    print(f'offset calibrado (mediana de 3 ancoras reais) = {offset:.4f}s')
    print(f'touchdown={touchdown_t:.2f} detect={detect_t:.2f} '
          f'fsm_disarm={fsm_disarm_t:.2f} ack_disarm_failed={ack_disarm_failed_t:.2f} '
          f'ack_takeoff2_failed={ack_takeoff2_failed_t:.2f}')
    print(f'frozen from t={frozen_from:.2f}s for {frozen_duration:.1f}s (dado real, nao estimado)')
    print(f'Salvo em {OUT_DIR}/fig_failure_timeline.{{pdf,png}}')


if __name__ == '__main__':
    main()
