"""Limiar adaptativo para acc_dev_from_g_max -- teste se normalizar o
limiar pelo PISO DE RUIDO DE VOO RECENTE (em vez de um limiar fixo
calibrado no voo inteiro, Tarefa 2) recupera log_37_c1 sem falso positivo.

Achado que motiva este modulo (F1, RELATORIO_FUNCIONAMENTO.md): o limiar
ESTATICO calibrado no voo INTEIRO de cada ciclo (P99, feature_separability.csv)
da log_37_c1=31.42 e log_37_c2=3.43 -- o pico real do toque de c1 (7.84
m/s^2) fica ABAIXO do proprio limiar porque o voo de c1 teve manobras
maiores que o toque, nao porque o toque em si seja fraco (o pico de c1 e
MAIOR que o de c2). A pergunta aqui: um limiar que se REESTIMA ao longo do
tempo usando so o passado RECENTE (nao o voo inteiro) separa melhor?

CAUSAL por construcao: em cada instante t, o piso de ruido usa apenas
amostras em [t - w_base_s - guard_s, t - guard_s] -- nunca amostras
futuras. O guard_s exclui os ultimos segundos antes de t da estimativa de
piso, para o proprio transiente do toque (quando t cai dentro dele) nao
contaminar a propria estimativa de piso que o esta avaliando.

A versao NAO-causal (so para contraste, ver make_results_adaptive.py) usa
o piso de TODO o regime de voo do ciclo (incluindo amostras posteriores a
t) -- um detector ao vivo nao teria esse numero disponivel no instante do
toque; serve so para mostrar se a recuperacao de c1, quando existir,
depende de informacao do futuro.
"""

PERCENTILE_BASE = 0.95


def _percentile(sorted_vals, p):
    idx = min(len(sorted_vals) - 1, int(round(p * (len(sorted_vals) - 1))))
    return sorted_vals[idx]


def causal_adaptive_series(feature_series, w_base_s, fator, guard_s, min_base_n=5):
    """feature_series: [(t, v)] ordenada. Para cada t com base suficiente,
    piso(t) = P95 de v em [t - w_base_s - guard_s, t - guard_s]; limiar(t) =
    fator * piso(t). Retorna [(t, v, limiar)] -- omite os t sem base
    suficiente (inicio do ciclo, antes de acumular w_base_s de historico)."""
    feature_series = sorted(feature_series)
    ts = [t for t, _ in feature_series]
    vs = [v for _, v in feature_series]
    out = []
    j0 = j1 = 0
    n = len(feature_series)
    for i in range(n):
        t_i = ts[i]
        base_start = t_i - w_base_s - guard_s
        base_end = t_i - guard_s
        while j0 < n and ts[j0] < base_start:
            j0 += 1
        while j1 < n and ts[j1] <= base_end:
            j1 += 1
        base_window = vs[j0:j1]
        if len(base_window) < min_base_n:
            continue
        piso = _percentile(sorted(base_window), PERCENTILE_BASE)
        out.append((t_i, vs[i], fator * piso))
    return out


def noncausal_constant_series(feature_series, voo_vals, fator):
    """Contraste NAO-causal: limiar constante = fator * P95(voo inteiro).
    voo_vals: valores da feature no regime de voo inteiro do ciclo (inclui
    amostras posteriores a cada t avaliado -- por isso 'olha o futuro')."""
    if len(voo_vals) < 5:
        return []
    piso = _percentile(sorted(voo_vals), PERCENTILE_BASE)
    limiar = fator * piso
    return [(t, v, limiar) for t, v in sorted(feature_series)]


def check_firing_series(triples, t_ref, t_disarm, lead_s):
    """triples: [(t, valor, limiar)]. Detecta bordas de subida (valor cruza
    o limiar corrente de baixo pra cima). Janela de disparo valido =
    [t_ref - lead_s, t_disarm + 2s] (mesmo lead_s/REGIME_GAP_S usado no
    resto do projeto para a zona ambigua de descida). Retorna dict com
    disparou_apos_toque, latencia_s, falso_positivo_voo (bool),
    false_fire_times (lista, para diagnostico do transiente especifico)."""
    if t_ref is None:
        return {'disparou_apos_toque': False, 'latencia_s': None,
                'falso_positivo_voo': False, 'false_fire_times': []}
    window_start = t_ref - lead_s
    window_end = t_disarm + 2.0
    prev = False
    fires_at = False
    latencia = None
    false_times = []
    for t, v, thr in triples:
        cur = v > thr
        if cur and not prev:
            if t < window_start:
                false_times.append(t)
            elif window_start <= t <= window_end and not fires_at:
                fires_at = True
                latencia = t - t_ref
        prev = cur
    return {'disparou_apos_toque': fires_at, 'latencia_s': latencia,
            'falso_positivo_voo': len(false_times) > 0,
            'false_fire_times': false_times}


def voo_max_transient_time(feature_series, t_arm, t_ref, lead_s, voo_min_lead_s):
    """Instante do MAIOR valor da feature no regime de voo (antes da janela
    de toque) -- generaliza o transiente de ~41 m/s^2 no meio do voo de c1
    (achado em touchdown_reference.py) para qualquer ciclo: e o pior caso
    de falso positivo candidato dentro do proprio voo."""
    voo_end = (t_ref - lead_s) if t_ref is not None else None
    voo = [(t, v) for t, v in feature_series
           if t_arm + voo_min_lead_s <= t and (voo_end is None or t <= voo_end)]
    if not voo:
        return None
    return max(voo, key=lambda x: x[1])[0]


def fired_near(false_fire_times, t_target, tol_s=1.0):
    if t_target is None:
        return False
    return any(abs(t - t_target) <= tol_s for t in false_fire_times)
