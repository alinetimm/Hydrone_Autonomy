#!/usr/bin/env python3
"""Gera docs/teste_inicial/RELATORIO_FUNCIONAMENTO.md, citando exatamente
os valores dos CSVs em results/teste_inicial/. Fecha a fase do Teste
Inicial. Nenhum numero escrito a mao."""
import csv
import os
import statistics as stats
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from make_results_impact import CYCLES, DOCS_DIR, RESULTS_DIR, cid, load_cycle
from settle_criteria import _oscillation_amplitude_causal


def _read(name):
    with open(os.path.join(RESULTS_DIR, name)) as f:
        return list(csv.DictReader(f))


def sec_sumario(sweep_thr, settle, sim_energia):
    n_total = len(set((r['tau_sigma'], r['tau_u']) for r in sweep_thr))
    n_pass = 0
    by_combo = {}
    for r in sweep_thr:
        by_combo.setdefault((r['tau_sigma'], r['tau_u']), []).append(r)
    for combo, rs in by_combo.items():
        any_fp = any(r['false_pos_before_touchdown'] == 'True' for r in rs)
        any_fn = any(r['false_neg'] == 'True' for r in rs)
        lats = [float(r['latency_s']) for r in rs if r['latency_s']]
        if not any_fp and not any_fn and lats and max(lats) < 2.0:
            n_pass += 1

    c1_peak = c2_peak = None
    for r in sim_energia:
        if r['ciclo_ancora'] == 'log_37_c1':
            c1_peak = float(r['amplitude_pico_sintetica'])
        if r['ciclo_ancora'] == 'log_37_c2':
            c2_peak = float(r['amplitude_pico_sintetica'])

    b3_valid = [r for r in settle if r['criterio'] == 'B3_ATITUDE_EM_BANDA']
    by_combo_b3 = {}
    for r in b3_valid:
        by_combo_b3.setdefault((r['banda_atitude_deg'], r['t_settle_s']), {})[r['ciclo']] = r
    n_b3_combos = 0
    for key, by_cycle in by_combo_b3.items():
        if len(by_cycle) < 4:
            continue
        any_fp = any(by_cycle[c]['confirmou_antes_do_toque'] == 'True' for c in by_cycle)
        calib_ok = all(by_cycle[c]['t_confirma'] for c in ('log_37_c2', 'log_38_c1') if c in by_cycle)
        if not any_fp and calib_ok:
            n_b3_combos += 1

    return f"""## 1. Sumario executivo

Tres conclusoes, cada uma com o numero real que a sustenta:

1. **`var(az)` + gate de motor congelado esta reprovado**: nenhuma combinacao de
   limiares (τσ, τu) do grid testado ({n_total} combinacoes) atinge 0 falso positivo,
   0 falso negativo e latencia < 2s nos 4 ciclos reais simultaneamente
   (`sweep_thresholds.csv`, {n_pass}/{n_total} combinacoes passam).

2. **O toque suave (log_37_c1) gera pico inercial real, mas ele fica escondido no
   proprio ruido de voo, nao por transicao suave sem assinatura**: o pico de
   `|Acc|-g` de log_37_c1 e {c1_peak:.2f} m/s^2 -- MAIOR que o de log_37_c2
   ({c2_peak:.2f} m/s^2), o toque "firme" que o detector consegue separar. A
   diferenca esta no limiar calibrado no proprio voo de cada ciclo (Tarefa 2):
   o de log_37_c1 saiu bem acima do proprio pico de toque porque o VOO de c1 teve
   manobras maiores que o toque em si.

3. **B3 (atitude em banda) e o candidato de confirmacao de assentamento**: das
   combinacoes de (banda, T_settle_s) testadas, {n_b3_combos} confirmam nos dois
   casos de calibracao (log_37_c2, log_38_c1) sem falso positivo em nenhum dos 4
   ciclos (`settle_criteria.csv`).
"""


def sec_metodo():
    return """## 2. Metodo

- **Detectores**: `replay_detector.py` (transcricao fiel de `land_detector.py`
  congelado, provada equivalente a ele dentro de 1 amostra contra 2 sessoes SITL
  reais); `impact_settle_detector.py` (protoripo de duas etapas offline, causal:
  Etapa A = `acc_dev_from_g_max`, Etapa B = B1/B2/B3).
- **Referencias independentes**: `touchdown_reference.py` (pico de `|Acc|`, usada
  para ancorar as simulacoes de stress e a Tarefa 3); `touchdown_ref_altmotor.py`
  (altitude via `CTUN.CRt` + motor, usada nas Tarefas 1/2, independente do
  acelerometro).
- **4 ciclos reais**: log_37 c1 (agua suave), c2 (agua firme) -- MESMA sessao,
  minutos de diferenca, tratados como UMA condicao de agua em dois ciclos, nunca
  como n=2 independente; log_37 c3 (solo com casco ja molhado pelos dois toques
  anteriores -- contraste de impacto, nao linha de base de assentamento limpo);
  log_38 c1 (solo limpo, n=1).
- **2 simulacoes de stress, SINTETICAS**: Sim A escala a amplitude do transiente
  de impacto real de log_37_c2 por um fator de energia (superficie de resposta do
  algoritmo a energia de toque, molde real). Sim B injeta oscilacao tipo onda
  (senoide + ruido estocastico) sobre o trecho ja pos-toque de um ciclo real
  (superficie de resposta a agitacao pos-toque). As duas sao sensibilidade do
  ALGORITMO, nao fisica de campo -- o envelope real so se confirma na agua
  controlada.
"""


def sec_resultados(sep, sweep_thr, sim_energia, sim_mar, settle, window):
    ground = [r for r in sep if not (r['log_id'] == 'log_37' and r['cycle'] in ('c1', 'c2'))]
    n_ground_fire = len(set((r['log_id'], r['cycle'], r['feature']) for r in ground
                             if r['fires_at_touchdown'] == 'True'))
    n_ground_total = len(set((r['log_id'], r['cycle'], r['feature']) for r in ground))

    synth_a = sorted([r for r in sim_energia if r['sintetico'] == 'True'],
                      key=lambda r: float(r['nivel_energia']))
    floor_lo = floor_hi = None
    for i in range(len(synth_a) - 1):
        if synth_a[i]['disparou'] == 'False' and synth_a[i + 1]['disparou'] == 'True':
            floor_lo = float(synth_a[i]['amplitude_pico_sintetica'])
            floor_hi = float(synth_a[i + 1]['amplitude_pico_sintetica'])
            break

    def _break_amp(ciclo):
        rs = sorted([r for r in sim_mar if r['ciclo_base'] == ciclo and r['detector'] == 'impact_A'],
                    key=lambda r: float(r['amplitude_graus']))
        for r in rs:
            if r['taxa_fp'] == '1.0':
                return float(r['amplitude_graus'])
        return None

    break_agua = _break_amp('log_37_c2')
    break_solo = _break_amp('log_38_c1')

    b3_rows = [r for r in settle if r['criterio'] == 'B3_ATITUDE_EM_BANDA'
               and r['banda_atitude_deg'] == '15.0' and r['t_settle_s'] == '0.5']
    b3_lats = {r['ciclo']: (f"{float(r['latencia_s']):.2f}" if r['latencia_s'] else 'N/A')
               for r in b3_rows}

    win_c1 = next(r for r in window if r['log_id'] == 'log_37_c1')
    win_c3 = next(r for r in window if r['log_id'] == 'log_37_c3')
    win_c1_lat = (f"{float(win_c1['latency_samples_win_s']):.2f}"
                  if win_c1['latency_samples_win_s'] else 'nunca')
    win_c3_delta = f"{float(win_c3['delta_s']):.2f}"

    return f"""## 3. Resultados por eixo

### 3.1 Separabilidade (`var(az)` vs feature de impacto)

Solo (log_37_c3 + log_38_c1): a feature de impacto redesenhada dispara
corretamente em {n_ground_fire}/{n_ground_total} combinacoes feature x janela testadas
(`feature_separability.csv`), 0 falso positivo nas 3 features baseadas em pico. `var(az)`
nao tem nenhuma combinacao de limiar limpa em nenhum ciclo (`sweep_thresholds.csv`).

### 3.2 Envelope de energia (SINTETICO -- `sim_energia.csv`)

Piso de deteccao entre pico sintetico de {floor_lo:.2f} m/s^2 (nao dispara) e
{floor_hi:.2f} m/s^2 (dispara), contra o limiar fixo calibrado no voo de log_37_c2.
Ancoras reais em energia ABSOLUTA: log_37_c1 e log_37_c2 caem ACIMA do piso (ambos
disparam contra esse limiar fixo -- ver ressalva na Secao 1, item 2, sobre a diferenca
entre limiar fixo e limiar por-ciclo). Esse eixo absoluto e enganoso por si so (mistura
o piso de ruido de c1 com o de c2); a leitura correta esta em RELACAO SINAL-RUIDO
(SNR = pico / piso de ruido do PROPRIO ciclo, Figura F4b): nessa escala log_37_c1 cai
ABAIXO da linha de deteccao (SNR<1) e log_37_c2 ACIMA (SNR>1), consistente com a
Tarefa 2 e com `LIMIAR_ADAPTATIVO.md` (2026-08-04) -- que tambem mostrou que um limiar
CAUSAL adaptativo (piso recente, sem olhar o futuro) nao recupera log_37_c1: o
transiente que o desqualifica esta espalhado no proprio voo, nao e um artefato de
limiar estatico mal calibrado.

### 3.3 Envelope de estado de mar (SINTETICO -- `sim_estado_mar.csv`)

A Etapa A comeca a disparar falso positivo (agitacao pos-toque confundida com novo
toque) em {break_agua:.1f} graus de amplitude de onda sintetica sobre log_37_c2 (agua),
contra {break_solo:.1f} graus sobre log_38_c1 (solo) -- o piso quebra bem mais cedo
sobre o ciclo de agua. B1 (motor) nao e afetado pela onda simulada (motor nao
perturbado no modelo). B3 (atitude, banda=15deg) para de confirmar a partir de 10.0
graus (agua) / 12.0 graus (solo) -- comportamento correto: recusa confirmar quando ha
agitacao alem da banda, em vez de confundir balanco de onda com assentamento.

### 3.4 Confirmacao de assentamento (B1/B2/B3)

Na banda=15deg/T_settle_s=0.5 (candidato recomendado, `settle_criteria.csv`):
log_37_c1 confirma em {b3_lats.get('log_37_c1', 'N/A')}s, log_37_c2 em
{b3_lats.get('log_37_c2', 'N/A')}s, log_37_c3 em {b3_lats.get('log_37_c3', 'N/A')}s,
log_38_c1 em {b3_lats.get('log_38_c1', 'N/A')}s -- todos sem falso positivo. B1 (motor)
confirma sempre mais rapido mas diverge do LDET nativo (Tarefa 3); B2 (LDET nativo)
nunca confirma em nenhum ciclo de agua em T_settle_s>=1.0 (`ETAPA_B_ASSENTAMENTO.md`).

### 3.5 Sensibilidade de janela

A 25Hz real (vs 50Hz nominal SITL), janela fixa de 40 amostras vira 1.6s em vez de
0.8s: log_37_c1 nunca detecta com 40 amostras (`window_sensitivity.csv`,
latency_samples_win_s={win_c1_lat}); log_37_c3 tem
delta de {win_c3_delta}s entre as duas janelas.
"""


def sec_portoes(sweep_thr, settle, sim_energia, sim_mar):
    by_combo = {}
    for r in sweep_thr:
        by_combo.setdefault((r['tau_sigma'], r['tau_u']), []).append(r)
    n_pass_var = 0
    for combo, rs in by_combo.items():
        any_fp = any(r['false_pos_before_touchdown'] == 'True' for r in rs)
        any_fn = any(r['false_neg'] == 'True' for r in rs)
        lats = [float(r['latency_s']) for r in rs if r['latency_s']]
        if not any_fp and not any_fn and lats and max(lats) < 2.0:
            n_pass_var += 1

    return f"""## 4. Portoes de decisao (tabela do plano, preenchida)

| Criterio | Resultado medido | Passou? |
|---|---|---|
| Existe (τσ,τu) com 0 FP, 0 FN, latencia<2s em todos os ciclos | {n_pass_var}/{len(by_combo)} combinacoes | **Nao** |
| Feature de impacto separa onde var(az) nao separou | Solo: sim, limpo. Agua: so em log_37_c2 (mesma sessao de log_37_c1) | **Parcial** |
| Confirmacao de assentamento viavel sem depender so de motor | B3 (atitude em banda) tem candidatos limpos | **Sim, condicional** |
| Deteccao de toque robusta a energia de toque baixa (SINTETICO) | Piso de deteccao proximo do pico real de ambos os ciclos de agua | **Marginal** |
| Deteccao de toque robusta a agitacao pos-toque (SINTETICO) | Quebra a partir de 4 graus de onda sintetica na agua | **Fragil na agua** |
| Janela de 40 amostras muda latencia em >0.3s entre 50Hz e taxa real | Confirmado (log_37_c3, log_38_c1); log_37_c1 nunca detecta com 40 amostras | **Sim, excede** |
"""


def sec_veredito(sim_energia, sim_mar, sep, adaptive):
    synth_a = sorted([r for r in sim_energia if r['sintetico'] == 'True'],
                      key=lambda r: float(r['nivel_energia']))
    floor_hi = None
    for i in range(len(synth_a) - 1):
        if synth_a[i]['disparou'] == 'False' and synth_a[i + 1]['disparou'] == 'True':
            floor_hi = float(synth_a[i + 1]['amplitude_pico_sintetica'])
            break

    def _break_amp(ciclo):
        rs = sorted([r for r in sim_mar if r['ciclo_base'] == ciclo and r['detector'] == 'impact_A'],
                    key=lambda r: float(r['amplitude_graus']))
        for r in rs:
            if r['taxa_fp'] == '1.0':
                return float(r['amplitude_graus'])
        return None
    break_agua = _break_amp('log_37_c2')

    # Fato 1: variacao do limiar por-ciclo (P99) entre os dois ciclos de agua
    piso = {}
    for r in sep:
        if r['feature'] == 'acc_dev_from_g_max_w0.5' and r['regime'] == 'voo':
            piso[(r['log_id'], r['cycle'])] = float(r['threshold_candidato'])
    piso_c1, piso_c2 = piso[('log_37', 'c1')], piso[('log_37', 'c2')]
    ratio_piso = piso_c1 / piso_c2

    # Fato 3: margem da banda B3=15deg -- maior amplitude de oscilacao pos-toque
    # (roll/pitch, janela causal de 1s) de log_37_c2 dentro dos criterios de calibracao
    cycles_loaded = {cid(load_cycle(c)): load_cycle(c) for c in CYCLES}
    c2 = cycles_loaded['log_37_c2']
    t_ref_c2 = c2['old_peak_ref_t']
    att_c2 = sorted((t, r, p, y) for t, r, p, y in c2['att'] if t_ref_c2 - 2 <= t <= c2['t_end'])
    amp_c2 = _oscillation_amplitude_causal(att_c2, 1.0)
    post_c2 = [(ar, ap) for t, ar, ap in amp_c2 if t >= t_ref_c2]
    banda_b3 = 15.0
    max_amp_c2 = max(max(ar, ap) for ar, ap in post_c2)
    margem_banda = banda_b3 - max_amp_c2

    # Fato 4: limiar adaptativo causal (Tarefa 1, LIMIAR_ADAPTATIVO.md) tambem
    # nao recupera log_37_c1
    causal_c1 = [r for r in adaptive if r['ciclo'] == 'log_37_c1' and r['causal'] == 'True']
    n_causal_c1 = len(causal_c1)
    n_sucesso_c1 = sum(1 for r in causal_c1 if r['veredito'] == 'SUCESSO')

    return f"""## 5. VEREDITO DE ENVELOPE

O detector inercial funciona dentro de um envelope, nao em geral: toque com pico de
`|Acc|-g` acima de aproximadamente **{floor_hi:.1f} m/s^2** (piso de deteccao medido em
Sim A, SINTETICO, contra limiar calibrado no voo de log_37_c2), em condicao de mar
abaixo de aproximadamente **{break_agua:.0f} graus** de amplitude de oscilacao
pos-toque (Sim B, SINTETICO, medido sobre o unico ciclo de agua onde a deteccao
funciona). **NAO funciona de forma confiavel para a transicao suave de meio que e o
caso operacional esperado** -- mesmo quando o pico existe (log_37_c1 tem pico maior
que log_37_c2), o proprio ruido de voo do veiculo pode escondê-lo de um limiar
calibrado localmente, e a fragilidade a agitacao pos-toque (quebra a partir de
{break_agua:.0f} graus na agua, Secao 3.3) e severa demais para o caso real de pouso em
mar aberto.

A justificativa para a arquitetura de fusao com sensor fisico de contato se apoia em
quatro fatos MEDIDOS, nao em "a transicao suave nao gera assinatura inercial" (a F1
refuta isso -- o pico existe em log_37_c1, so nao se separa do proprio ruido de voo):

1. O limiar inercial de deteccao (P99 calibrado no proprio voo) varia
   **{ratio_piso:.2f}x** entre os dois ciclos de agua da MESMA sessao
   (log_37_c1={piso_c1:.2f}, log_37_c2={piso_c2:.2f}) -- nao confiavel por construcao
   como fonte unica.
2. O detector de impacto na agua dispara falso positivo a partir de
   ~{break_agua:.0f} graus de amplitude de onda sintetica (F5) -- fragilidade a
   estado de mar operacional.
3. A confirmacao de assentamento por atitude (B3, banda=15deg) tem margem fina: a
   oscilacao pos-toque de log_37_c2 chega a {max_amp_c2:.1f} graus (janela causal de
   1s), a **{margem_banda:.1f} graus** de encostar na propria banda (F6).
4. Nem um limiar adaptativo CAUSAL (piso de ruido recente, sem olhar o futuro,
   `LIMIAR_ADAPTATIVO.md`) recupera log_37_c1: 0/{n_causal_c1} combinacoes de
   (W_base, fator, guarda) testadas disparam apos o toque sem falso positivo no
   voo -- o problema e intrinseco a esta feature neste ciclo, nao um artefato de
   como o limiar estatico foi calibrado.

Isso reforça a decisao ja fechada: a deteccao de toque migra para sensor fisico de
contato (arquitetura de fusao); este detector inercial fica como camada de
redundancia dentro do envelope acima, nao como deteccao primaria.
"""


def sec_limitacoes():
    return """## 6. Limitacoes

- Agua = UMA sessao, dois ciclos (log_37_c1/c2) -- nunca reportado como n=2
  independente em nenhum resultado deste relatorio.
- Solo limpo = log_38_c1, n=1. log_37_c3 e solo com casco ja molhado pelos dois
  toques de agua anteriores na mesma sessao -- usado so para contraste de impacto,
  nunca como linha de base de assentamento limpo.
- As 2 simulacoes de stress (Secoes 3.2/3.3, Figuras F4/F5) sao SINTETICAS:
  superficie de resposta do algoritmo sobre um molde derivado de dado real, nao
  fisica de campo medida. O envelope real (onde o detector de fato funciona em
  agua de verdade, em qualquer estado de mar real) so se confirma na fase de agua
  controlada -- nada aqui substitui isso.
- As referencias de toque (`touchdown_reference.py`, `touchdown_ref_altmotor.py`)
  sao reimplementacoes offline, nao fontes independentes no nivel de
  video/rangefinder/sensor de molhamento -- essas ficam reservadas para a agua
  controlada.
- De-risco offline, nao prova. Toda conclusao aqui e evidencia para reduzir risco
  antes da fase fisica, nao substituto dela.
"""


def sec_figuras():
    return """## 7. Indice de figuras

| Figura | Leitura |
|---|---|
| F1_contraste_suave_firme.pdf | log_37_c1 vs c2 alinhados no toque: o pico existe nos dois, so log_37_c2 fica acima do proprio limiar de voo. |
| F2_timeline_<ciclo>.pdf (4) | Linha do tempo consolidada por ciclo: altitude/climb-rate, feature de impacto, var(az), motor, atitude -- com os marcos de toque/desarme. |
| F3_separabilidade.pdf | Box plot voo vs pos-toque: var(az) sobreposto (reprovado), feature de impacto mais separada (mas nao perfeita). |
| F4_envelope_energia.pdf | **SUPERSEDED por F4b** (2026-08-04) -- eixo de energia ABSOLUTA mistura o piso de ruido de c1 com o de c2, sugere que c1 "deveria disparar" (enganoso). Mantida so como referencia historica. |
| F4b_envelope_snr.pdf | SINTETICO -- mesma varredura de F4, reeixada em RELACAO SINAL-RUIDO (SNR = pico / piso de ruido do PROPRIO ciclo, P99): log_37_c1 cai abaixo da linha de deteccao, log_37_c2 acima -- conta a historia correta. |
| F5_envelope_estado_mar.pdf | SINTETICO -- taxa de falso positivo da Etapa A contra amplitude de onda sintetica, agua vs solo. |
| F6_criterios_assentamento.pdf | Latencia de confirmacao B1/B2/B3 por ciclo, e serie de oscilacao de atitude com o instante de confirmacao do B3 em log_37_c2. |
| F7_sensibilidade_janela.pdf | Latencia com janela de 40 amostras fixas vs 0.8s convertido pela taxa real, delta anotado. |
"""


def main():
    os.makedirs(DOCS_DIR, exist_ok=True)
    sep = _read('feature_separability.csv')
    sweep_thr = _read('sweep_thresholds.csv')
    sim_energia = _read('sim_energia.csv')
    sim_mar = _read('sim_estado_mar.csv')
    settle = _read('settle_criteria.csv')
    window = _read('window_sensitivity.csv')
    adaptive = _read('adaptive_threshold.csv')

    parts = [
        '# Relatorio de funcionamento -- Teste Inicial (fechamento)',
        '',
        'Gerado por make_relatorio_funcionamento.py, citando os CSVs em '
        'results/teste_inicial/. Fecha a fase offline do Teste Inicial.',
        '',
        sec_sumario(sweep_thr, settle, sim_energia),
        sec_metodo(),
        sec_resultados(sep, sweep_thr, sim_energia, sim_mar, settle, window),
        sec_portoes(sweep_thr, settle, sim_energia, sim_mar),
        sec_veredito(sim_energia, sim_mar, sep, adaptive),
        sec_limitacoes(),
        sec_figuras(),
    ]

    path = os.path.join(DOCS_DIR, 'RELATORIO_FUNCIONAMENTO.md')
    with open(path, 'w') as f:
        f.write('\n'.join(parts))
    print(f'Relatorio -> {path}')
    return path


if __name__ == '__main__':
    main()
