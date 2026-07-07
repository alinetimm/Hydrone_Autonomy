#!/usr/bin/env python3
"""Analise de tuning dos thresholds do land_detector.py.

Fontes de dados:
- run_20260707_145444: 13 ciclos guiados pela FSM (hover real, mas o "pouso"
  reportado pela FSM e um falso positivo por causa do latch de _detectado
  -- serve so para estatisticas de HOVER real).
- run_20260707_150756, _151550, _151838: 3 pousos reais e completos,
  comandados manualmente (arm->takeoff->land) sem a FSM interferir, permitindo
  o ArduPilot descer e desarmar de verdade (auto-disarm proprio dele).
"""
import csv
import statistics as stats

HOVER_RUN = '/home/aline/hydrone_ws/data/run_20260707_145444'
DESCENT_RUNS = [
    '/home/aline/hydrone_ws/data/run_20260707_150756',
    '/home/aline/hydrone_ws/data/run_20260707_151550',
    '/home/aline/hydrone_ws/data/run_20260707_151838',
]
N = 40  # janela do land_detector.py


def load_csv(path, cols):
    with open(path) as f:
        r = csv.reader(f)
        next(r)
        return [tuple(float(row[c]) for c in cols) for row in r]


def rolling_var(imu_rows, n=N):
    """Replica _variancia_az(): variancia populacional sobre as ultimas n amostras de az."""
    out = []
    window = []
    for t, az in imu_rows:
        window.append(az)
        if len(window) > n:
            window.pop(0)
        if len(window) == n:
            m = sum(window) / n
            v = sum((a - m) ** 2 for a in window) / n
            out.append((t, v))
    return out


def sample_at_or_before(series, t):
    """Ultimo valor de series (lista (t,val) ordenada) com timestamp <= t."""
    best = None
    for st, v in series:
        if st <= t:
            best = v
        else:
            break
    return best


def phase_stats(series, t0, t1):
    vals = [v for t, v in series if t0 <= t < t1]
    if not vals:
        return None
    return {
        'n': len(vals), 'min': min(vals), 'max': max(vals),
        'mean': stats.mean(vals), 'std': stats.pstdev(vals) if len(vals) > 1 else 0.0,
    }


def find_touchdown(odom_rows, disarm_t):
    """Instante de pouso real: varre de tras para frente a partir do desarme
    confirmado, achando o inicio do trecho sustentado (>=0.5s) com z<0.15 e
    |vz|<0.05 que termina no desarme. Evita confundir com o idle pre-decolagem."""
    window = [(t, z, vz) for t, z, vz in odom_rows if t <= disarm_t]
    window.sort(key=lambda r: r[0])
    i = len(window) - 1
    if i < 0 or not (window[i][1] < 0.15 and abs(window[i][2]) < 0.05):
        return None
    start = window[i][0]
    while i >= 0 and window[i][1] < 0.15 and abs(window[i][2]) < 0.05:
        start = window[i][0]
        i -= 1
    return start


def find_descent_start(odom_rows, touchdown_t, lookback_s=30.0):
    """Ultimo instante antes do touchdown com vz < -0.05 precedido por hover
    (altitude alta), varrendo de tras para frente a partir do touchdown."""
    window = [(t, z, vz) for t, z, vz in odom_rows if touchdown_t - lookback_s <= t <= touchdown_t]
    window.sort(key=lambda r: r[0], reverse=True)
    descent_end = None
    for t, z, vz in window:
        if vz < -0.05:
            descent_end = t
        elif descent_end is not None:
            break
    return descent_end


# ---------- 1) HOVER real (13 ciclos guiados por FSM) ----------
fsm = load_csv(f'{HOVER_RUN}/fsm_transitions.csv', [0])
with open(f'{HOVER_RUN}/fsm_transitions.csv') as f:
    r = csv.reader(f)
    next(r)
    fsm_rows = [(float(row[0]), row[1]) for row in r]

imu_hover = load_csv(f'{HOVER_RUN}/imu.csv', [0, 3])
motor_hover = load_csv(f'{HOVER_RUN}/motor_out.csv', [0, 1, 2, 3, 4])
motor_hover_mean = [(t, (m1 + m2 + m3 + m4) / 4) for t, m1, m2, m3, m4 in motor_hover]
var_hover = rolling_var(imu_hover)

hover_windows = []
for i in range(len(fsm_rows) - 1):
    t, state = fsm_rows[i]
    if state == 'HOVER':
        t_next = fsm_rows[i + 1][0]
        hover_windows.append((t, t_next))

hover_var_stats = [phase_stats(var_hover, t0, t1) for t0, t1 in hover_windows]
hover_u_stats = [phase_stats(motor_hover_mean, t0, t1) for t0, t1 in hover_windows]
hover_var_stats = [s for s in hover_var_stats if s]
hover_u_stats = [s for s in hover_u_stats if s]

# ---------- 2) DESCIDA + SOLO reais (3 pousos completos) ----------
descent_reports = []
for run in DESCENT_RUNS:
    odom = load_csv(f'{run}/odom.csv', [0, 3, 6])
    armed = load_csv(f'{run}/armed.csv', [0, 1])
    imu = load_csv(f'{run}/imu.csv', [0, 3])
    motor = load_csv(f'{run}/motor_out.csv', [0, 1, 2, 3, 4])
    motor_mean = [(t, (m1 + m2 + m3 + m4) / 4) for t, m1, m2, m3, m4 in motor]
    var_series = rolling_var(imu)

    # instante do comando de takeoff = primeiro t onde armed vira 1
    arm_t = next((t for t, v in armed if v == 1), None)
    disarm_t = next((t for t, v in armed if t > arm_t and v == 0), None)
    touchdown_t = find_touchdown(odom, disarm_t)
    descent_start_t = find_descent_start(odom, touchdown_t)

    descida_var = phase_stats(var_series, descent_start_t, touchdown_t)
    descida_u = phase_stats(motor_mean, descent_start_t, touchdown_t)
    solo_var = phase_stats(var_series, touchdown_t, touchdown_t + 5.0)
    solo_u = phase_stats(motor_mean, touchdown_t, touchdown_t + 5.0)

    descent_reports.append({
        'run': run.split('/')[-1],
        'arm_t': arm_t, 'descent_start_t': descent_start_t,
        'touchdown_t': touchdown_t, 'disarm_t': disarm_t,
        'latency_disarm_s': disarm_t - touchdown_t if disarm_t else None,
        'descida_var': descida_var, 'descida_u': descida_u,
        'solo_var': solo_var, 'solo_u': solo_u,
    })

# ---------- 3) Tabela ----------
print('=' * 100)
print('TABELA DE TUNING')
print('=' * 100)
print()
print(f'HOVER real (n={len(hover_u_stats)} janelas, run {HOVER_RUN.split("/")[-1]}):')
print(f'  var(az): mean of means = {stats.mean(s["mean"] for s in hover_var_stats):.6f}, '
      f'max of maxs = {max(s["max"] for s in hover_var_stats):.6f}')
print(f'  u_mean : mean of means = {stats.mean(s["mean"] for s in hover_u_stats):.4f} +/- '
      f'{stats.pstdev([s["mean"] for s in hover_u_stats]):.4f}, '
      f'min of mins = {min(s["min"] for s in hover_u_stats):.4f}')
print()

for rep in descent_reports:
    print(f'--- {rep["run"]} ---')
    print(f'  touchdown_t={rep["touchdown_t"]:.3f}  disarm_t={rep["disarm_t"]:.3f}  '
          f'latencia_auto_disarm={rep["latency_disarm_s"]:.2f}s')
    print(f'  DESCIDA  var(az): min={rep["descida_var"]["min"]:.6f} max={rep["descida_var"]["max"]:.6f} '
          f'mean={rep["descida_var"]["mean"]:.6f}')
    print(f'  DESCIDA  u_mean : min={rep["descida_u"]["min"]:.4f} max={rep["descida_u"]["max"]:.4f} '
          f'mean={rep["descida_u"]["mean"]:.4f}')
    print(f'  SOLO     var(az): min={rep["solo_var"]["min"]:.6f} max={rep["solo_var"]["max"]:.6f} '
          f'mean={rep["solo_var"]["mean"]:.6f}')
    print(f'  SOLO     u_mean : min={rep["solo_u"]["min"]:.4f} max={rep["solo_u"]["max"]:.4f} '
          f'mean={rep["solo_u"]["mean"]:.4f}')
    print()

global_min_descida_u = min(rep['descida_u']['min'] for rep in descent_reports)
global_max_solo_u = max(rep['solo_u']['max'] for rep in descent_reports)
global_min_descida_var = min(rep['descida_var']['min'] for rep in descent_reports)
global_max_solo_var = max(rep['solo_var']['max'] for rep in descent_reports)

print('=' * 100)
print('SEPARACAO GLOBAL (para escolha dos thresholds)')
print('=' * 100)
print(f'u_mean:  max(solo)={global_max_solo_u:.4f}   min(descida)={global_min_descida_u:.4f}')
print(f'var(az): max(solo)={global_max_solo_var:.6f}  min(descida)={global_min_descida_var:.6f}')

# ---------- 4) Salvar tabela em CSV ----------
with open('/home/aline/hydrone_ws/tuning/tuning_table.csv', 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['fase', 'run', 'n', 'var_az_min', 'var_az_max', 'var_az_mean', 'var_az_std',
                'u_mean_min', 'u_mean_max', 'u_mean_mean', 'u_mean_std'])
    for i, (vs, us) in enumerate(zip(hover_var_stats, hover_u_stats)):
        w.writerow(['HOVER', f'ciclo_{i+1}', vs['n'], vs['min'], vs['max'], vs['mean'], vs['std'],
                    us['min'], us['max'], us['mean'], us['std']])
    for rep in descent_reports:
        w.writerow(['DESCIDA', rep['run'], rep['descida_var']['n'],
                    rep['descida_var']['min'], rep['descida_var']['max'],
                    rep['descida_var']['mean'], rep['descida_var']['std'],
                    rep['descida_u']['min'], rep['descida_u']['max'],
                    rep['descida_u']['mean'], rep['descida_u']['std']])
        w.writerow(['SOLO', rep['run'], rep['solo_var']['n'],
                    rep['solo_var']['min'], rep['solo_var']['max'],
                    rep['solo_var']['mean'], rep['solo_var']['std'],
                    rep['solo_u']['min'], rep['solo_u']['max'],
                    rep['solo_u']['mean'], rep['solo_u']['std']])
print()
print('Tabela salva em tuning_table.csv')


# ---------- 5) Validacao por simulacao do algoritmo exato ----------
def simulate_detector(imu_rows, motor_rows, tau_sigma, tau_u, t_settle, n=N):
    """Replica land_detector._avaliar() amostra a amostra (ordenado por t)."""
    events = sorted([(t, 'imu', az) for t, az in imu_rows] +
                     [(t, 'motor', u) for t, u in motor_rows])
    az_window = []
    motor_mean = 1.0
    t_assentado = None
    detectado = False
    detect_t = None
    first_false_positive_t = None
    for t, kind, val in events:
        if kind == 'imu':
            az_window.append(val)
            if len(az_window) > n:
                az_window.pop(0)
        else:
            motor_mean = val
        if len(az_window) < n:
            continue
        m = sum(az_window) / n
        var = sum((a - m) ** 2 for a in az_window) / n
        assentado = (var < tau_sigma) and (motor_mean < tau_u)
        if assentado:
            if t_assentado is None:
                t_assentado = t
            elif (t - t_assentado) >= t_settle and not detectado:
                detectado = True
                detect_t = t
        else:
            t_assentado = None
    return detect_t


print()
print('=' * 100)
print('VALIDACAO: simulando o algoritmo exato contra os 3 pousos reais')
print('=' * 100)


def validate(tau_sigma, tau_u, t_settle=1.0):
    print(f'\ntau_sigma={tau_sigma}  tau_u={tau_u}  T_d={t_settle}s  N={N}')
    ok_all = True
    for run in DESCENT_RUNS:
        odom = load_csv(f'{run}/odom.csv', [0, 3, 6])
        armed = load_csv(f'{run}/armed.csv', [0, 1])
        imu = load_csv(f'{run}/imu.csv', [0, 3])
        motor = load_csv(f'{run}/motor_out.csv', [0, 1, 2, 3, 4])
        motor_mean = [(t, (m1 + m2 + m3 + m4) / 4) for t, m1, m2, m3, m4 in motor]
        arm_t = next((t for t, v in armed if v == 1), None)
        disarm_t = next((t for t, v in armed if t > arm_t and v == 0), None)
        touchdown_t = find_touchdown(odom, disarm_t)
        # so avalia a partir de 2s depois do arm, pra nao pegar o idle pre-decolagem
        imu_f = [(t, az) for t, az in imu if t >= arm_t + 2.0]
        motor_f = [(t, u) for t, u in motor_mean if t >= arm_t + 2.0]
        detect_t = simulate_detector(imu_f, motor_f, tau_sigma, tau_u, t_settle)
        if detect_t is None:
            print(f'  {run.split("/")[-1]}: NUNCA detectou (falha)')
            ok_all = False
            continue
        latency = detect_t - touchdown_t
        status = 'OK' if -0.05 <= latency <= 2.0 else ('FALSO POSITIVO' if latency < 0 else 'LATENCIA ALTA')
        if status != 'OK':
            ok_all = False
        print(f'  {run.split("/")[-1]}: touchdown={touchdown_t:.3f} detect={detect_t:.3f} '
              f'latencia={latency:+.3f}s  [{status}]')
    return ok_all


validate(0.15, 0.10, 1.0)   # thresholds atuais (buggy)
validate(0.20, 0.30, 1.0)   # proposta

print()
print('=' * 100)
print('CHECAGEM EXTRA: detector dispara durante os 13 ciclos de HOVER puro?')
print('=' * 100)
imu_all = load_csv(f'{HOVER_RUN}/imu.csv', [0, 3])
motor_all_raw = load_csv(f'{HOVER_RUN}/motor_out.csv', [0, 1, 2, 3, 4])
motor_all = [(t, (m1 + m2 + m3 + m4) / 4) for t, m1, m2, m3, m4 in motor_all_raw]
for t0, t1 in hover_windows:
    imu_h = [(t, az) for t, az in imu_all if t0 <= t < t1]
    motor_h = [(t, u) for t, u in motor_all if t0 <= t < t1]
    d = simulate_detector(imu_h, motor_h, 0.20, 0.30, 1.0)
    print(f'  HOVER [{t0:.3f}, {t1:.3f}): {"DISPAROU (falso positivo!)" if d else "nao disparou (OK)"}')

