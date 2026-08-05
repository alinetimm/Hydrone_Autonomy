"""Referencia independente de toque para o Teste Inicial.

process_data.py NAO existe neste repositorio nem em nenhum lugar
encontrado nesta maquina (diagnostico enviado e confirmado com o usuario
em 2026-08-03). Este modulo reimplementa, a partir da descricao do
proprio PLANO_TESTES_DETECTOR_HW.md, o metodo de "pico de variancia de
|Acc| sob motor ativo": um evento fisico (transiente de impacto) DIFERENTE
do que land_detector.py mede (patamar quieto pos-toque), para nao validar
o detector contra si mesmo.

Isso NAO e uma fonte independente no mesmo nivel de video/rangefinder/
sensor de molhamento -- essas so entram na fase de agua controlada
(secao correspondente do plano). Aqui e a melhor referencia possivel
com o dado offline hoje disponivel, e o RESULTS.md deste teste deixa
essa limitacao explicita.
"""
MOTOR_ACTIVE_THRESHOLD = 0.15  # motor_mean acima disso = motor ainda ligado


def rolling_variance_seconds(series, window_s):
    """series: [(t, x)] ordenada por t. Janela em SEGUNDOS (nao amostras):
    para cada ponto i, variancia de x nos ultimos window_s segundos
    terminando em t_i (janela causal, como o detector real)."""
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
        m = sum(window) / len(window)
        v = sum((x - m) ** 2 for x in window) / len(window)
        out.append((t_i, v))
    return out


def _motor_at(motor_series_sorted, t):
    """Ultimo valor de motor_mean com timestamp <= t (segura por hold,
    igual a land_detector._motor_mean entre mensagens)."""
    val = 1.0
    for tm, m in motor_series_sorted:
        if tm > t:
            break
        val = m
    return val


def find_touchdown_ref(acc_mag, motor_mean, t_arm, t_disarm, window_s=0.8,
                        motor_active_threshold=MOTOR_ACTIVE_THRESHOLD,
                        search_window_before_disarm_s=10.0):
    """Pico de variancia de |Acc| enquanto o motor ainda esta ativo, dentro
    de [t_arm, t_disarm]. Restringe a busca aos ultimos
    search_window_before_disarm_s segundos antes do desarme: inspecionando
    log_37 (ciclo de 40.4s) a olho, ha um transiente maior no meio do voo
    (t~224, |Acc| pico ~41 m/s^2, quase certamente uma manobra ou solavanco)
    e um segundo, menor, colado no desarme (t~247.3-247.9, |Acc| pico
    ~17.6 m/s^2, 0.3-0.9s antes do desarme) -- fisicamente o segundo e' o
    toque, o primeiro nao. Sem essa restricao o metodo pega o maior pico
    do voo inteiro, nao o do pouso. Ciclos mais curtos que a janela usam o
    ciclo inteiro.

    Retorna (t_ref, var_peak); (None, None) se nao houver amostra
    suficiente ou nenhum instante com motor ativo na janela de busca.
    """
    cycle_acc = sorted((t, a) for t, a in acc_mag if t_arm <= t <= t_disarm)
    if len(cycle_acc) < 10:
        return None, None

    var_series = rolling_variance_seconds(cycle_acc, window_s)
    motor_cycle = sorted((t, m) for t, m in motor_mean if t_arm <= t <= t_disarm + 1.0)

    t_search_start = max(t_arm, t_disarm - search_window_before_disarm_s)
    candidates = [(t, v) for t, v in var_series
                  if t >= t_search_start and _motor_at(motor_cycle, t) >= motor_active_threshold]
    if not candidates:
        return None, None
    t_ref, v_peak = max(candidates, key=lambda tv: tv[1])
    return t_ref, v_peak
