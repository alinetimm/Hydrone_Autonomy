"""Reimplementacao amostra-a-amostra do algoritmo de
hydrone_maneuver/land_detector.py (CONGELADO, NAO EDITADO -- ver
FROZEN.md). Nao importa nem chama o no ROS; e uma transcricao literal da
logica de _variancia_az()/_avaliar() para uso offline sobre listas de
amostras (SITL ou logs .BIN reais), preservando o detalhe que importa:
_avaliar() roda num TIMER PERIODICO de 0.05s (20 Hz), nao e disparada pela
chegada de mensagem. Os callbacks de IMU/motor/armed so atualizam estado;
quem decide e o tick.

Qualquer mudanca de comportamento aqui e um bug do harness, nao do
detector -- a prova de equivalencia (prove_equivalence.py) existe
exatamente para pegar isso antes de rodar contra dado real.
"""
from collections import deque

DEFAULT_WINDOW_N = 40
DEFAULT_TAU_SIGMA = 0.20
DEFAULT_TAU_U = 0.30
DEFAULT_T_SETTLE = 1.0
DEFAULT_N_MOTORS = 4
EVAL_PERIOD_S = 0.05  # cadencia do create_timer(0.05, self._avaliar) congelado


class DetectorState:
    """Estado de LandDetector, replicado passo a passo. Metodos on_* =
    callbacks (so atualizam estado); evaluate() = _avaliar()."""

    def __init__(self, window_n=DEFAULT_WINDOW_N, tau_sigma=DEFAULT_TAU_SIGMA,
                 tau_u=DEFAULT_TAU_U, t_settle=DEFAULT_T_SETTLE):
        self.window_n = window_n
        self.tau_sigma = tau_sigma
        self.tau_u = tau_u
        self.t_settle = t_settle
        self._az = deque(maxlen=window_n)
        self._motor_mean = 1.0
        self._t_assentado = None
        self._detectado = False
        self._armed = False

    def on_imu(self, az: float) -> None:
        self._az.append(az)

    def on_motor(self, motor_mean: float) -> None:
        self._motor_mean = motor_mean

    def on_armed(self, armed: bool) -> None:
        if armed and not self._armed:
            self._detectado = False
            self._t_assentado = None
        self._armed = armed

    def _variancia_az(self):
        n = len(self._az)
        if n < self.window_n:
            return None
        media = sum(self._az) / n
        return sum((a - media) ** 2 for a in self._az) / n

    def evaluate(self, now: float):
        """Retorna (var, detectado). var e None se a janela ainda nao
        estiver cheia (mesma semantica de retorno antecipado de
        _avaliar())."""
        var = self._variancia_az()
        if var is None:
            return None, self._detectado

        assentado = (var < self.tau_sigma) and (self._motor_mean < self.tau_u)
        if assentado:
            if self._t_assentado is None:
                self._t_assentado = now
            elif (now - self._t_assentado) >= self.t_settle and not self._detectado:
                self._detectado = True
        else:
            self._t_assentado = None
            self._detectado = False
        return var, self._detectado


def simulate(imu_samples, motor_samples, armed_samples, t_start=None, t_end=None,
             window_n=DEFAULT_WINDOW_N, tau_sigma=DEFAULT_TAU_SIGMA,
             tau_u=DEFAULT_TAU_U, t_settle=DEFAULT_T_SETTLE,
             eval_period_s=EVAL_PERIOD_S):
    """Simulacao a eventos discretos, fiel ao timer periodico congelado.

    imu_samples/motor_samples/armed_samples: iteraveis de (t, valor),
    nao precisam vir ordenados. t_start default = primeiro timestamp
    disponivel entre as tres fontes (aproxima o instante de construcao do
    no -- a fase exata do primeiro tick pode desviar em ate 1 amostra
    disso, tolerancia que a prova de equivalencia ja cobre).

    Retorna lista de (t_eval, var_or_None, detectado) nos instantes de
    avaliacao (a cada eval_period_s), replicando exatamente o que
    /hydrone/land_detected teria publicado.
    """
    state = DetectorState(window_n, tau_sigma, tau_u, t_settle)
    imu_samples = sorted(imu_samples)
    motor_samples = sorted(motor_samples)
    armed_samples = sorted(armed_samples)

    if t_start is None:
        firsts = [s[0][0] for s in (imu_samples, motor_samples, armed_samples) if s]
        t_start = min(firsts) if firsts else 0.0
    if t_end is None:
        lasts = [s[-1][0] for s in (imu_samples, motor_samples, armed_samples) if s]
        t_end = max(lasts) if lasts else t_start

    i_imu = i_motor = i_armed = 0
    n_imu, n_motor, n_armed = len(imu_samples), len(motor_samples), len(armed_samples)

    out = []
    t_eval = t_start
    while t_eval <= t_end:
        while i_imu < n_imu and imu_samples[i_imu][0] <= t_eval:
            state.on_imu(imu_samples[i_imu][1])
            i_imu += 1
        while i_motor < n_motor and motor_samples[i_motor][0] <= t_eval:
            state.on_motor(motor_samples[i_motor][1])
            i_motor += 1
        while i_armed < n_armed and armed_samples[i_armed][0] <= t_eval:
            state.on_armed(armed_samples[i_armed][1])
            i_armed += 1

        var, detectado = state.evaluate(t_eval)
        out.append((t_eval, var, detectado))
        t_eval += eval_period_s

    return out


def rising_edges(series):
    """t das transicoes False->True numa serie [(t, bool), ...] ja em ordem."""
    out = []
    prev = False
    for t, v in series:
        if v and not prev:
            out.append(t)
        prev = v
    return out
