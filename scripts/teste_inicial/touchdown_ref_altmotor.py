"""Referencia de toque por altitude+motor, independente da feature de
impacto (variancia/pico/jerk de |Acc|) que os detectores sob teste usam --
evita validar o detector contra si mesmo (touchdown_reference.py, a
referencia de pico antiga, cai nesse problema por usar o mesmo tipo de
sinal que o land_detector: accel).

Duas descobertas de calibracao que mudaram o desenho deste modulo:

1. BARO.Alt NAO estabiliza num nivel de "superficie" fixo em nenhum dos 4
   ciclos -- deriva continuamente por varios metros mesmo segundos depois
   do desarme (ex.: log_37_c2 sobe de 8m a 12m+ na janela ao redor do
   desarme). Nao ha RFND em nenhum log. Por isso a condicao de altitude usa
   TAXA DE VARIACAO, nao nivel absoluto: "desce ao nivel de superficie e
   estabiliza" fisicamente significa "para de descer e segura".

2. A derivada causal ingenua de BARO.Alt (climb_rate_series() abaixo, ainda
   incluida para transparencia) e boa demais pra ser usavel: calibrado
   contra ~27s do log ANTES do arme (veiculo comprovadamente parado, motor
   desligado), o "climb rate" que sai dessa derivada tem desvio-padrao de
   1.1-1.7 m/s dependendo da janela de suavizacao -- ruido do sensor, nao
   movimento real. Threshold apertado o suficiente pra nao confundir com
   descida real (varios m/s por segundo tipicos aqui) nunca fecha; threshold
   frouxo o suficiente pra tolerar o ruido de repouso fica satisfeito quase
   o tempo todo, inclusive em pleno voo. Nao ha meio-termo utilizavel com
   este sensor.

   Por isso a condicao de altitude usa CTUN.CRt -- a taxa de subida ja
   fundida pelo EKF (que combina baro com outras fontes internamente).
   Calibrado no mesmo trecho parado: desvio-padrao 0.48 m/s, pico 1.32 m/s;
   durante descida real (log_37_c3, 370-373s) fica entre -0.93 e -1.93 m/s
   -- separacao real, ainda que modesta. Usar CRt NAO reintroduz a
   circularidade que este modulo existe pra evitar: e uma estimativa de
   velocidade filtrada e de baixa frequencia, fisicamente diferente do
   transiente de impacto de curta janela que a feature sob teste (Tarefa 2)
   mede -- nao e o mesmo tipo de evento.

Cruza com throttle (motor_mean, mesma normalizacao/n_motors de
extract_bin_log.py) abaixo de um piso.
"""

# Threshold calibrado contra ~27s de log_37 antes do 1o arme (parado,
# motor desligado): CTUN.CRt tem desvio-padrao 0.48 m/s e pico 1.32 m/s
# nesse trecho. 1.5 m/s fica acima do ruido de repouso com folga e abaixo
# da faixa de descida real observada (0.93-1.93 m/s de magnitude).
DEFAULT_CRATE_FLOOR = 1.5
DEFAULT_MOTOR_FLOOR = 0.30


def climb_rate_series(baro_series, smooth_s=0.4):
    """Derivada causal ingenua de BARO.Alt (m/s) -- mantida para
    transparencia/comparacao (ver descoberta 2 acima), NAO usada por
    find_touchdown_ref_altmotor por padrao."""
    baro_series = sorted(baro_series)
    out = []
    j = 0
    for i in range(len(baro_series)):
        t_i, a_i = baro_series[i]
        while baro_series[j][0] < t_i - smooth_s:
            j += 1
        t_j, a_j = baro_series[j]
        dt = t_i - t_j
        if dt <= 0:
            continue
        out.append((t_i, (a_i - a_j) / dt))
    return out


def _last_sustained_start(series_bool, t_end):
    """series_bool: [(t, bool)] ordenada, t <= t_end. Acha o inicio do
    ultimo trecho contiguo True terminando na ultima amostra <= t_end.
    Retorna None se a ultima amostra disponivel ja for False."""
    window = [(t, v) for t, v in series_bool if t <= t_end]
    if not window:
        return None
    i = len(window) - 1
    if not window[i][1]:
        return None
    start = window[i][0]
    while i >= 0 and window[i][1]:
        start = window[i][0]
        i -= 1
    return start


def find_touchdown_ref_altmotor(climb_rate, motor_mean, t_arm, t_disarm,
                                 crate_floor=DEFAULT_CRATE_FLOOR,
                                 motor_floor=DEFAULT_MOTOR_FLOOR):
    """climb_rate: [(t, m/s)] -- normalmente data['climb_rate'] (CTUN.CRt)
    de extract_bin_log.extract(). motor_mean: [(t, motor_mean)].

    Retorna dict:
      t_ref: instante da referencia, ou None
      confidence: 'high' (altitude e motor concordam, gap<=1s) ou 'low'
                  (nao concordam / so uma condicao sustenta -- caso
                  esperado na agua, casco boiando)
      t_alt_candidate, t_motor_candidate: instantes de cada condicao
                  isoladamente (barra de erro quando confidence='low')
      note: texto curto explicando o caso
    """
    crate_cycle = [(t, v) for t, v in climb_rate if t_arm <= t <= t_disarm]
    motor_cycle = [(t, m) for t, m in motor_mean if t_arm <= t <= t_disarm]
    if len(crate_cycle) < 5 or not motor_cycle:
        return {'t_ref': None, 'confidence': 'undefined',
                't_alt_candidate': None, 't_motor_candidate': None,
                'note': 'amostra insuficiente'}

    crate_low = [(t, abs(v) < crate_floor) for t, v in crate_cycle]
    motor_low = [(t, m < motor_floor) for t, m in motor_cycle]

    t_alt = _last_sustained_start(crate_low, t_disarm)
    t_motor = _last_sustained_start(motor_low, t_disarm)

    if t_alt is None and t_motor is None:
        return {'t_ref': None, 'confidence': 'undefined',
                't_alt_candidate': None, 't_motor_candidate': None,
                'note': 'nem altitude nem motor estabilizam antes do desarme'}

    if t_alt is not None and t_motor is not None:
        t_ref = max(t_alt, t_motor)
        gap = abs(t_alt - t_motor)
        if gap <= 1.0:
            confidence = 'high'
            note = f'altitude e motor concordam (gap={gap:.2f}s)'
        else:
            confidence = 'low'
            note = (f'altitude e motor sustentam separadamente mas com gap grande '
                     f'({gap:.2f}s) -- provavel instabilidade (agua)')
        return {'t_ref': t_ref, 'confidence': confidence,
                't_alt_candidate': t_alt, 't_motor_candidate': t_motor, 'note': note}

    t_ref = t_alt if t_alt is not None else t_motor
    which = 'altitude' if t_alt is not None else 'motor'
    return {'t_ref': t_ref, 'confidence': 'low',
            't_alt_candidate': t_alt, 't_motor_candidate': t_motor,
            'note': f'so {which} sustenta ate o desarme -- a outra condicao nunca fecha '
                    f'(provavel casco boiando, sem estabilizar)'}
