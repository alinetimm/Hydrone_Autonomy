"""Protótipo de detector em duas etapas (offline, causal, pasta de
analise -- NAO vira no ROS ainda; so promovido depois de provar offline).

Etapa A (gatilho de impacto): a feature recomendada na Tarefa 2
(acc_dev_from_g_max -- desvio maximo de |Acc| em relacao a g, janela
causal em segundos) cruza tau_impact. Arma um latch em t_impact. Causal:
so olha amostras <= t.

Etapa B (confirmacao de assentamento), depois do latch: a Tarefa 3 mediu
gate de motor VIAVEL nos dois ciclos de agua (ū<tau_u sustenta em <1s),
mas tambem achou que isso DIVERGE do LDET nativo do ArduPilot, que nunca
sustenta condicao de pousado nos mesmos ciclos -- ou seja, "motor confirma"
aqui pode ser mais permissivo que assentamento de verdade. Por isso este
modulo aceita tres modos de Etapa B, nao so o motor:
  'motor'              -- so ū < tau_u sustentado (o que a Tarefa 3 aprovou)
  'movement'           -- so a feature de impacto de volta a uma banda
                           baixa (movement_floor) sustentada
  'motor_and_movement' -- as duas condicoes precisam segurar juntas
  'motor_or_movement'  -- qualquer uma sustenta
declara land em t_land quando a condicao escolhida se sustenta por
T_settle_s seguidos.
"""


class ImpactSettleState:
    def __init__(self, tau_impact, tau_u, t_settle_s, movement_floor,
                 settle_mode='motor'):
        self.tau_impact = tau_impact
        self.tau_u = tau_u
        self.t_settle_s = t_settle_s
        self.movement_floor = movement_floor
        self.settle_mode = settle_mode

        self.latched = False
        self.t_impact = None
        self.t_land = None
        self._t_settle_start = None
        self._last_feature_v = None
        self._last_motor_v = 1.0

    def on_feature(self, t, value):
        if not self.latched and value > self.tau_impact:
            self.latched = True
            self.t_impact = t
        self._last_feature_v = value
        if self.latched and self.t_land is None:
            self._evaluate(t)

    def on_motor(self, t, motor_mean):
        self._last_motor_v = motor_mean
        if self.latched and self.t_land is None:
            self._evaluate(t)

    def _evaluate(self, t):
        motor_ok = self._last_motor_v < self.tau_u
        move_ok = (self._last_feature_v is not None
                   and self._last_feature_v < self.movement_floor)

        if self.settle_mode == 'motor':
            cond = motor_ok
        elif self.settle_mode == 'movement':
            cond = move_ok
        elif self.settle_mode == 'motor_and_movement':
            cond = motor_ok and move_ok
        elif self.settle_mode == 'motor_or_movement':
            cond = motor_ok or move_ok
        else:
            raise ValueError(f'settle_mode desconhecido: {self.settle_mode}')

        if cond:
            if self._t_settle_start is None:
                self._t_settle_start = t
            elif (t - self._t_settle_start) >= self.t_settle_s:
                self.t_land = t
        else:
            self._t_settle_start = None


def simulate(feature_series, motor_series, tau_impact, tau_u, t_settle_s,
             movement_floor, settle_mode='motor'):
    """feature_series: [(t, valor)] causal (ja calculada por
    impact_features.py, janela em segundos). motor_series: [(t, motor_mean)].
    Mescla os dois fluxos em ordem cronologica (mesmo padrao de
    replay_detector.simulate) e retorna o estado final com t_impact/t_land.
    """
    state = ImpactSettleState(tau_impact, tau_u, t_settle_s, movement_floor, settle_mode)

    events = [(t, 'feature', v) for t, v in feature_series]
    events += [(t, 'motor', v) for t, v in motor_series]
    events.sort(key=lambda e: e[0])

    for t, kind, v in events:
        if kind == 'feature':
            state.on_feature(t, v)
        else:
            state.on_motor(t, v)

    return state
