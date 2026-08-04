"""Tres criterios de confirmacao de assentamento (Etapa B), ancorados na
referencia de toque ja existente (touchdown_reference.py, so acelerometro
-- nao depende de motor, LDET ou atitude, entao serve de ancora comum e
nao-circular para comparar os tres). Este passo NAO detecta toque -- isso
migrou para sensor fisico de contato (arquitetura de fusao, doc a parte).
E so sobre o que confirma "assentou" depois do toque.

B1 MOTOR: u_mean < tau_u sustentado por T_settle_s (o que a Tarefa 4 ja usa).

B2 LDET_NATIVO: reconstroi do LDET.Count do log -- tempo desde o ultimo
reset (Count caiu em vez de subir) sustentado por T_settle_s. Nao usa
tau_u nem banda -- e o proprio criterio do firmware.

B3 ATITUDE_EM_BANDA: |roll| e |pitch| dentro de uma banda segura E motor
cortado (< tau_u), sustentado por T_settle_s, SEM exigir velocidade
angular -> 0. Adicionalmente exige que a AMPLITUDE de oscilacao de
roll/pitch numa janela causal (pico-a-pico, mesma banda como limiar) tambem
esteja dentro da banda -- distingue "momentaneamente nivelado" de
"realmente parado", sem exigir estacionaridade total como o B2."""


def _last_sustained_start(series_bool, t_end):
    """series_bool: [(t, bool)] ordenada, t <= t_end. Inicio do ultimo
    trecho contiguo True terminando na ultima amostra <= t_end. None se a
    ultima amostra ja for False."""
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


def _hold_at(series_sorted, t, default):
    """Ultimo valor de series_sorted (ja ordenada) com timestamp <= t."""
    val = default
    for tv, v in series_sorted:
        if tv > t:
            break
        val = v
    return val


def b1_motor(motor_mean, t_ref, t_end, tau_u, t_settle_s):
    """Retorna t_confirma ou None. Confirma no primeiro instante em que
    u_mean<tau_u ja se sustenta ha T_settle_s (a partir de t_ref)."""
    motor_cycle = sorted((t, m) for t, m in motor_mean if t_ref <= t <= t_end)
    low = [(t, m < tau_u) for t, m in motor_cycle]
    for i, (t, ok) in enumerate(low):
        if not ok:
            continue
        start = _last_sustained_start(low[:i + 1], t)
        if start is not None and (t - start) >= t_settle_s:
            return t
    return None


def b2_ldet_nativo(ldet, t_ref, t_end, t_settle_s):
    """Retorna t_confirma ou None. 'Sustenta sem reset por T_settle_s':
    tempo desde o ultimo reset (Count caiu em relacao a amostra anterior)
    >= T_settle_s."""
    series = sorted((t, c) for t, c in ldet if t_ref <= t <= t_end)
    if not series:
        return None
    t_last_reset = series[0][0]
    prev_count = series[0][1]
    for t, count in series:
        if count < prev_count:
            t_last_reset = t
        prev_count = count
        if count > 0 and (t - t_last_reset) >= t_settle_s:
            return t
    return None


def _oscillation_amplitude_causal(att, window_s):
    """Amplitude pico-a-pico causal de |roll| e |pitch| numa janela de
    window_s segundos terminando em cada amostra. Retorna
    [(t, amp_roll, amp_pitch)]."""
    att = sorted(att)
    ts = [t for t, _, _, _ in att]
    rolls = [r for _, r, _, _ in att]
    pitches = [p for _, _, p, _ in att]
    out = []
    j = 0
    for i in range(len(att)):
        t_i = ts[i]
        while ts[j] < t_i - window_s:
            j += 1
        wr = rolls[j:i + 1]
        wp = pitches[j:i + 1]
        if len(wr) < 3:
            continue
        out.append((t_i, max(wr) - min(wr), max(wp) - min(wp)))
    return out


def b3_atitude_em_banda(att, motor_mean, t_ref, t_end, tau_u, banda_deg,
                         t_settle_s, amp_window_s=1.0):
    """Retorna (t_confirma ou None, amp_series) -- amp_series retornada
    para as figuras. Condicao instantanea: |roll|<banda E |pitch|<banda E
    motor<tau_u. Condicao adicional: amplitude de oscilacao causal de
    roll/pitch (pico-a-pico na janela amp_window_s) tambem < banda. As
    duas sustentadas juntas por T_settle_s."""
    att_cycle = sorted((t, r, p, y) for t, r, p, y in att if t_ref <= t <= t_end)
    if not att_cycle:
        return None, []
    amp_series = _oscillation_amplitude_causal(att_cycle, amp_window_s)
    amp_by_t = {t: (ar, ap) for t, ar, ap in amp_series}
    motor_sorted = sorted((t, m) for t, m in motor_mean if t_ref - 2.0 <= t <= t_end)

    cond_series = []
    for t, roll, pitch, yaw in att_cycle:
        if t not in amp_by_t:
            continue
        amp_roll, amp_pitch = amp_by_t[t]
        motor_v = _hold_at(motor_sorted, t, 1.0)
        instant_ok = abs(roll) < banda_deg and abs(pitch) < banda_deg and motor_v < tau_u
        amp_ok = amp_roll < banda_deg and amp_pitch < banda_deg
        cond_series.append((t, instant_ok and amp_ok))

    for i, (t, ok) in enumerate(cond_series):
        if not ok:
            continue
        start = _last_sustained_start(cond_series[:i + 1], t)
        if start is not None and (t - start) >= t_settle_s:
            return t, amp_series
    return None, amp_series
