"""Candidatos a feature de impacto para substituir var(az) (reprovada no
Teste Inicial original). Todas CAUSAIS (so usam amostras <= t) e com janela
SEMPRE em segundos, convertida para amostras pela taxa real de cada log --
nunca amostras fixas (esse foi um dos bugs que o Teste Inicial original
encontrou)."""
import math

G = 9.80665


def causal_rolling_stat(series, window_s, stat='var'):
    """series: [(t, x)] ordenada. Janela causal de window_s segundos
    terminando em cada t. stat: 'var' | 'max' | 'max_abs'."""
    series = sorted(series)
    ts = [t for t, _ in series]
    xs = [x for _, x in series]
    out = []
    j = 0
    for i in range(len(series)):
        t_i = ts[i]
        while ts[j] < t_i - window_s:
            j += 1
        window = xs[j:i + 1]
        if len(window) < 3:
            continue
        if stat == 'var':
            m = sum(window) / len(window)
            v = sum((x - m) ** 2 for x in window) / len(window)
            out.append((t_i, v))
        elif stat == 'max':
            out.append((t_i, max(window)))
        elif stat == 'max_abs':
            out.append((t_i, max(abs(x) for x in window)))
    return out


def jerk_series(imu_acc):
    """|d(Acc_vetor)/dt|, causal (diferenca com a amostra anterior).
    imu_acc: [(t, ax, ay, az)]."""
    imu_acc = sorted(imu_acc)
    out = []
    for i in range(1, len(imu_acc)):
        t0, ax0, ay0, az0 = imu_acc[i - 1]
        t1, ax1, ay1, az1 = imu_acc[i]
        dt = t1 - t0
        if dt <= 0:
            continue
        j = math.sqrt((ax1 - ax0) ** 2 + (ay1 - ay0) ** 2 + (az1 - az0) ** 2) / dt
        out.append((t1, j))
    return out


def _euler_to_rotmat_body_to_ned(roll_deg, pitch_deg, yaw_deg):
    """Rotacao ZYX padrao aeroespacial, corpo (FRD) -> NED."""
    r, p, y = math.radians(roll_deg), math.radians(pitch_deg), math.radians(yaw_deg)
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def vertical_specific_force_series(imu_acc, att):
    """Componente Z-NED (vertical, down+) do vetor de aceleracao do corpo
    rotacionado pela atitude (roll/pitch/yaw em graus, ATT.Roll/Pitch/Yaw).
    Reimplementado do zero (process_data.py nao existe neste repositorio).
    att: [(t, roll_deg, pitch_deg, yaw_deg)]. Segura (hold) a ultima
    atitude conhecida em cada amostra de IMU -- mesmo padrao causal usado
    no resto do harness."""
    imu_acc = sorted(imu_acc)
    att = sorted(att)
    out = []
    j = 0
    n_att = len(att)
    for t, ax, ay, az in imu_acc:
        while j + 1 < n_att and att[j + 1][0] <= t:
            j += 1
        if not att or att[j][0] > t:
            continue
        _, roll, pitch, yaw = att[j]
        R = _euler_to_rotmat_body_to_ned(roll, pitch, yaw)
        z_ned = R[2][0] * ax + R[2][1] * ay + R[2][2] * az
        out.append((t, z_ned))
    return out


def acc_deviation_from_g(acc_mag):
    return [(t, abs(a - G)) for t, a in acc_mag]


FEATURES = {
    'var_acc_mag': {
        'label': 'var(|Acc|) em janela causal',
        'compute': lambda ctx, w: causal_rolling_stat(ctx['acc_mag'], w, 'var'),
    },
    'jerk_peak': {
        'label': 'pico de |d(Acc)/dt| (jerk) em janela causal',
        'compute': lambda ctx, w: causal_rolling_stat(ctx['jerk'], w, 'max_abs'),
    },
    'vert_force_var': {
        'label': 'var(forca especifica vertical rotacionada) em janela causal',
        'compute': lambda ctx, w: causal_rolling_stat(ctx['vert_force'], w, 'var'),
    },
    'vert_force_peak_dev': {
        'label': 'pico de |forca especifica vertical - media do ciclo| em janela causal',
        'compute': lambda ctx, w: causal_rolling_stat(
            [(t, abs(v - ctx['vert_force_mean'])) for t, v in ctx['vert_force']], w, 'max'),
    },
    'acc_dev_from_g_max': {
        'label': 'desvio maximo de |Acc| em relacao a g em janela causal',
        'compute': lambda ctx, w: causal_rolling_stat(ctx['acc_dev_g'], w, 'max'),
    },
}


def build_feature_context(imu_acc, acc_mag, att):
    vert_force = vertical_specific_force_series(imu_acc, att)
    vert_force_mean = (sum(v for _, v in vert_force) / len(vert_force)) if vert_force else 0.0
    return {
        'imu_acc': imu_acc,
        'acc_mag': acc_mag,
        'jerk': jerk_series(imu_acc),
        'att': att,
        'vert_force': vert_force,
        'vert_force_mean': vert_force_mean,
        'acc_dev_g': acc_deviation_from_g(acc_mag),
    }
