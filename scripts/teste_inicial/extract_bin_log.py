"""Extrai series de IMU/RCOU/ARM de um log .BIN real do ArduPilot
(DataFlash) via pymavlink, no mesmo formato (t, valor) usado por
replay_detector.py. Nao depende de nenhum topico ROS -- e leitura de log
offline."""
import math

from pymavlink import mavutil

# (pwm - PWM_MIN) / PWM_SPAN, clamp [0,1] -- mesma normalizacao de
# ardupilot_bridge.py._on_servo_output_raw (congelado), aplicada aqui a
# RCOU do log.
PWM_MIN = 1000.0
PWM_SPAN = 1000.0
N_MOTORS = 4  # mesmo default de land_detector.py (n_motors), ver ressalva no RESULTS.md


def _norm_pwm(pwm):
    return min(1.0, max(0.0, (pwm - PWM_MIN) / PWM_SPAN))


def extract(bin_path, n_motors=N_MOTORS, imu_instance=0, baro_instance=0):
    """Retorna dict com:
      imu_az:   [(t, az)]                 -- accel Z corpo, m/s^2 (raw, sem rotacao)
      imu_acc:  [(t, ax, ay, az)]         -- as 3 componentes, p/ |Acc|
      motor_mean: [(t, motor_mean)]       -- media normalizada dos N_MOTORS primeiros canais RCOU
      armed:    [(t, bool)]               -- bordas de ARM (0/1)
      baro:     [(t, alt)]                -- altitude barometrica, m (instancia 0, ruidosa -- ver
                                              touchdown_ref_altmotor.py)
      climb_rate: [(t, crt)]              -- CTUN.CRt (climb rate fundido por EKF), m/s
      att:      [(t, roll_deg, pitch_deg, yaw_deg)] -- ATT
      ldet:     [(t, count)]              -- LDET.Count (contador de debounce do
                                              land-detector nativo do ArduPilot; reseta
                                              a 0 sempre que a condicao de "pousado"
                                              e interrompida)

    Este Pixhawk grava 3 instancias de IMU e 2 de BARO (campo 'I') no mesmo
    timestamp -- so a instancia 0 de cada uma e usada, equivalente aos
    streams unicos (SCALED_IMU, altitude primaria) que a ponte ao vivo
    consumiria; misturar as instancias infla falsamente a taxa de
    amostragem e, no caso do BARO, mistura duas leituras que discordam em
    metros entre si (achado ao calibrar touchdown_ref_altmotor.py).
    """
    mlog = mavutil.mavlink_connection(bin_path)
    imu_az, imu_acc, motor_mean, armed, baro, climb_rate, att, ldet = \
        [], [], [], [], [], [], [], []

    while True:
        msg = mlog.recv_match(type=['IMU', 'RCOU', 'ARM', 'BARO', 'CTUN', 'ATT', 'LDET'],
                               blocking=False)
        if msg is None:
            break
        t = getattr(msg, '_timestamp', None)
        if t is None:
            continue
        mtype = msg.get_type()
        if mtype == 'IMU':
            if getattr(msg, 'I', 0) != imu_instance:
                continue
            imu_az.append((t, float(msg.AccZ)))
            imu_acc.append((t, float(msg.AccX), float(msg.AccY), float(msg.AccZ)))
        elif mtype == 'RCOU':
            chans = [getattr(msg, f'C{i}', None) for i in range(1, n_motors + 1)]
            chans = [c for c in chans if c is not None]
            if chans:
                mean_norm = sum(_norm_pwm(c) for c in chans) / len(chans)
                motor_mean.append((t, mean_norm))
        elif mtype == 'ARM':
            armed.append((t, bool(msg.ArmState)))
        elif mtype == 'BARO':
            if getattr(msg, 'I', 0) != baro_instance:
                continue
            baro.append((t, float(msg.Alt)))
        elif mtype == 'CTUN':
            climb_rate.append((t, float(msg.CRt) / 100.0))  # cm/s -> m/s
        elif mtype == 'ATT':
            att.append((t, float(msg.Roll), float(msg.Pitch), float(msg.Yaw)))
        elif mtype == 'LDET':
            ldet.append((t, int(msg.Count)))

    imu_az.sort()
    imu_acc.sort()
    motor_mean.sort()
    armed.sort()
    baro.sort()
    climb_rate.sort()
    att.sort()
    ldet.sort()
    return {'imu_az': imu_az, 'imu_acc': imu_acc, 'motor_mean': motor_mean,
            'armed': armed, 'baro': baro, 'climb_rate': climb_rate, 'att': att,
            'ldet': ldet}


def arm_disarm_cycles(armed):
    """Mesma logica de real_arm_disarm_pairs (analyze_runs.py), sobre as
    bordas de ARM do log .BIN em vez de /hydrone/armed."""
    pairs, state, t_arm = [], 0, None
    for t, v in armed:
        v = int(v)
        if v == 1 and state == 0:
            t_arm = t
        elif v == 0 and state == 1 and t_arm is not None:
            pairs.append((t_arm, t))
            t_arm = None
        state = v
    if t_arm is not None:
        pairs.append((t_arm, None))
    return pairs


def acc_magnitude(imu_acc):
    return [(t, math.sqrt(ax * ax + ay * ay + az * az)) for t, ax, ay, az in imu_acc]
