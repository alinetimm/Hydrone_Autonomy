# Teste Inicial — resultados (replay offline contra logs .BIN reais)

Gerado por `scripts/teste_inicial/make_results.py`, citando exatamente os valores dos
CSVs em `results/teste_inicial/`. Nenhum número escrito à mão.

## Pré-requisito: prova de equivalência

`scripts/teste_inicial/prove_equivalence.py`, rodado contra 2 sessões SITL reais
(`run_20260722_133914`, `run_20260715_133006`): **PASSOU nas duas** — 22/22 bordas de
subida de `land_detected` reproduzidas pelo replay dentro de 1 amostra (0.05s) do
`land_detector.py` congelado, calibrando a fase do tick a partir do próprio
`land_det.csv` de cada sessão. `replay_detector.py` é uma transcrição fiel, não uma
reimplementação aproximada.

## Ressalva de proveniência (leia antes dos números)

`process_data.py`, citado no plano como pipeline já existente, **não foi encontrado em
nenhum lugar desta máquina** (busca no filesystem inteiro e em todo o histórico git
deste repositório). `touchdown_reference.py` é uma reimplementação nova, escrita a
partir da própria descrição do plano ("pico de variância de `|Acc|` sob motor ativo,
gate de RCOU"), com uma restrição adicional (busca só nos últimos 10s antes do
desarme) necessária porque a busca irrestrita pegava um transiente maior no meio do
voo em vez do toque real — verificado a olho em `log_37_c1` (pico de `|Acc|`=41 m/s²
em t≈224s, 24s antes do desarme, contra um pico real de toque de 17.6 m/s² em
t≈247.3s, 0.9s antes do desarme). **Esta referência não é uma fonte independente no
nível de vídeo/rangefinder/sensor de molhamento** — essas só entram na fase de água
controlada. É a melhor referência possível com o dado disponível offline, e evita
validar o detector contra si mesmo (usa o pico de impacto, não o patamar quieto que o
próprio detector mede).

Os dois arquivos usados (`log_37_UnknownDate.bin`, `log_38_UnknownDate.bin`,
`ArduCopter V4.6.3 92b0cd78`, `FRAME_CLASS=4`/OctaQuad) foram confirmados pelo usuário
como voos reais do Hydrone com toque em água, após eu ter inicialmente identificado o
conjunto errado (`00000178-183.BIN` são `ArduRover V4.5.7` — logs do USV Whiteboat, não
do drone). `land_detector.py` usa `n_motors=4` por padrão e a ponte ao vivo herdaria
esse valor também num octaquad; a referência aqui replica esse comportamento (média dos
4 primeiros canais RCOU), não os 8 motores reais — ver Limitações.

## Ciclos extraídos

4 ciclos completos (arm→disarm reais, via `ARM` do log), taxa efetiva de IMU medida em
~25 Hz (não 50 Hz como em SITL) nos dois logs:

| ciclo | duração | fs | touchdown_ref | gap ref→desarme |
|---|---|---|---|---|
| log_37_c1 | 40.4s | 25.0Hz | t=248.14 | 0.08s |
| log_37_c2 | 4.9s | 25.0Hz | t=308.78 | 1.84s |
| log_37_c3 | 18.4s | 25.0Hz | t=373.86 | 0.86s |
| log_38_c1 | 16.3s | 25.0Hz | t=159.08 | 1.28s |

## Resultado 1: sweep de limiares (`sweep_thresholds.csv`, 468 linhas — 13×9 combinações × 4 ciclos)

Nos limiares validados em SITL (τσ=0.20, τu=0.30, T_d=1.0s):

| ciclo | falso positivo | falso negativo | latência |
|---|---|---|---|
| log_37_c1 | não | **sim** | — (nunca detecta) |
| log_37_c2 | não | não | 4.69s |
| log_37_c3 | não | não | 2.66s |
| log_38_c1 | não | não | 2.53s |

Nenhuma combinação (τσ, τu) do grid inteiro (13 valores de τσ × 9 de τu = 117 combos)
atinge 0 falso positivo, 0 falso negativo **e** latência < 2s nos 4 ciclos
simultaneamente. A melhor combinação por 0 FP/0 FN sozinho é (τσ=3.0, τu=0.1) — ou
seja, a variância efetivamente desligada e o gate de motor muito mais apertado que o
calibrado em SITL — com latência máxima de **2.99s**, ainda acima do critério de 2s.
Só 17 das 117 combinações atingem 0 FP/0 FN, e todas exigem τu=0.10 (SITL usa 0.30);
subir τu para perto de 0.30 reintroduz falso positivo em pelo menos um ciclo.

## Resultado 2: `regime_stats.csv` — var(az) por regime

```
log_37_c1  voo        n=919  var_az mean=1.975  std=6.516  (min=0.0015  max=40.89)
log_37_c1  pos_toque  n=127  var_az mean=1.206  std=1.446  (min=0.0130  max=4.28)
log_37_c3  voo        n=349  var_az mean=0.389  std=0.567  (min=0.0082  max=1.81)
log_37_c3  pos_toque  n=147  var_az mean=2.170  std=4.616  (min=0.00002 max=12.77)
log_38_c1  voo        n=287  var_az mean=0.300  std=0.437  (min=0.0042  max=1.43)
log_38_c1  pos_toque  n=157  var_az mean=12.58  std=24.85  (min=0.00003 max=65.66)
```
(tabela completa, incluindo `descida`, em `results/teste_inicial/regime_stats.csv`)

Em `log_37_c3` e `log_38_c1`, a média de `var(az)` **pós-toque é maior que em voo** —
o oposto do que o algoritmo assume. Em todos os três ciclos com amostra em ambos os
regimes, as distribuições de `var(az)` se sobrepõem amplamente (min de `pos_toque`
sempre bem abaixo de τσ=0.20, mas a média sempre bem acima). `τσ=0.20` — calibrado em
SITL, onde o ruído do acelerômetro é próximo de zero — está muito abaixo da própria
variância de voo real na maior parte do tempo, exatamente a suspeita central do plano:
o termo de variância quase nunca é satisfeito por si só, e quando o detector funciona
(log_37_c2/c3, log_38_c1), é o gate de motor que está fazendo o trabalho de
discriminação, com a variância passando raramente e por acaso.

## Resultado 3: `window_sensitivity.csv` — bug de janela confirmado em dado real

```
log_37_c1  fs=25.02Hz  latency(40 amostras)=—       latency(0.8s real)=4.53s   delta=—  (log_37_c1 nunca detecta com 40 amostras)
log_37_c2  fs=25.01Hz  latency(40 amostras)=4.69s    latency(0.8s real)=4.39s   delta=0.30s
log_37_c3  fs=25.02Hz  latency(40 amostras)=2.66s    latency(0.8s real)=1.91s   delta=0.75s
log_38_c1  fs=25.00Hz  latency(40 amostras)=2.53s    latency(0.8s real)=1.73s   delta=0.80s
```
A 25 Hz real (contra 50 Hz nominal de SITL), 40 amostras fixas viram uma janela de
1.6s em vez de 0.8s. Em 2 dos 3 ciclos onde a comparação é possível, `delta_s` excede
0.3s (0.75s e 0.80s); o terceiro fica exatamente no limite (0.30s).

## Portões de decisão (aplicando a tabela do plano)

| Critério | Resultado medido | Passou? |
|---|---|---|
| Existe (τσ,τu) com 0 FP, 0 FN, latência<2s em todos os logs | 0 de 117 combinações | **Não** |
| var(az) pós-toque separa de voo | Sobreposição ampla; média pós-toque às vezes maior que em voo | **Não separa** |
| Gate de motor sozinho evita falha | Só com τu=0.10 (vs 0.30 do SITL), e ainda assim latência máx. 2.99s > 2s | **Degradado, não passa no critério de velocidade** |
| Janela de 40 amostras muda latência em >0.3s entre 50Hz e taxa real | 0.75s e 0.80s em 2 de 3 ciclos medidos | **Sim, excede** |

**Veredito por leitura mecânica da tabela do plano: Não-vai para a formulação atual**
(nenhuma combinação de limiares passa no portão de velocidade+confiabilidade
combinado) **e** correção de janela obrigatória antes de qualquer fase física
(portão da janela também dispara, independentemente do veredito de limiar).

A ressalva de proveniência acima (referência de toque não é `process_data.py`, só 2
logs, 4 ciclos, airframe octaquad reduzido a 4 motores) significa que isso é evidência
de des-risco, não uma prova definitiva — exatamente o papel que o plano atribui a esta
fase. A pergunta de viabilidade continua sendo decidida na água controlada, não aqui.

## Limitações explícitas

- 2 logs, 4 ciclos — amostra pequena.
- `touchdown_reference.py` é reimplementação minha a partir da descrição do plano, não
  o `process_data.py` original (que não existe neste repositório).
- `log_37`/`log_38` são octaquad (`FRAME_CLASS=4`, 8 motores); `land_detector.py` usa
  `n_motors=4` por padrão e só a média dos 4 primeiros canais RCOU entra no gate —
  mesma limitação que a ponte ao vivo teria neste airframe, não introduzida pelo
  harness.
- IMU tem 3 instâncias no log (`I=0,1,2`); só a instância 0 foi usada, análoga ao único
  stream SCALED_IMU que a ponte ao vivo consome.
- `RCOU` de `00000178-183.BIN` (os logs ArduRover, não usados aqui) está zerado/travado
  — não avaliar esse conjunto para nada relacionado a motor.

---

# Redesenho: feature de impacto + confirmação em duas etapas

Continuação após o veredito acima (`var(az)` reprovado: não separa voo de pós-toque,
0/117 combinações passam). Gerado por `make_results_impact.py` e
`make_results_impact_settle.py`, citando os CSVs em `results/teste_inicial/`.

## Classificação água/solo confirmada por revisão humana (2026-08-03)

Por **ciclo**, não por arquivo (ver `CLASSIFICACAO_LOGS.md`):
`log_37_c1` e `log_37_c2` = **a mesma sessão de água**, minutos de diferença — tratados
em toda parte abaixo como UMA condição observada em dois ciclos, nunca como duas
amostras independentes. `log_37_c3` = solo com casco já molhado (contraste de impacto
válido, não linha de base de assentamento limpo). `log_38_c1` = único solo limpo, n=1.

## Tarefa 1 — referência de toque independente (`TAREFA1_REFERENCIA.md`)

`touchdown_ref_altmotor.py`: climb-rate (`CTUN.CRt`, EKF) + motor, sem acelerômetro.
Calibração descartou a derivada crua de `BARO.Alt` (ruído de repouso 1.1–1.7 m/s,
maior que a própria taxa de descida real) em favor de `CTUN.CRt` (ruído de repouso
0.48 m/s, descida real 0.93–1.93 m/s — separação real).

| ciclo | confiança | ref. alt+motor | ref. pico (antiga) | divergência |
|---|---|---|---|---|
| log_37_c1 (água) | baixa | 247.52 | 248.14 | −0.62s |
| log_37_c2 (água) | baixa | 309.72 | 308.78 | +0.94s |
| log_37_c3 (solo molhado) | **alta** | 373.72 | 373.86 | −0.14s |
| log_38_c1 (solo limpo) | **alta** | 158.67 | 159.08 | −0.42s |

A referência independente confirma a classificação da Tarefa 0 por um caminho
totalmente diferente (altitude+motor, não atitude/LDET/decaimento de impacto): baixa
confiança exatamente nos dois ciclos de água, alta exatamente nos dois de solo.

## Tarefa 2 — separabilidade de feature de impacto (`feature_separability.csv`, 160 linhas)

4 features (`var(|Acc|)`, `jerk`, força específica vertical rotacionada, desvio máx.
de `|Acc|` a g) × 4 janelas (0.3/0.5/0.8/1.2s) × 4 ciclos, limiar candidato = percentil
99 de voo, critério de disparo causal na janela `[touchdown_ref − 1.0s, t_disarm + 2s]`
(o impacto físico precede a referência de assentamento por ~0.2–0.4s, confirmado a
olho em `log_38_c1`: `var(|Acc|)` sobe de 0.03 a 222 começando 0.22s antes de
`touchdown_ref`).

- **Solo (log_37_c3 + log_38_c1): 40/40 combinações disparam corretamente**; as três
  features de pico (`jerk_peak`, `acc_dev_from_g_max`, `vert_force_peak_dev`) com
  **0 falso positivo**; as duas de variância têm 1–3 falsos positivos por várias
  centenas de amostras de voo (consistente com o desenho do limiar em 1%).
- **Água: assimétrico dentro da mesma sessão.** `log_37_c2`: 19/20 combinações
  disparam com **0 falso positivo**. `log_37_c1`: **0/20** — nenhuma feature em
  nenhuma janela separa impacto de voo nesse ciclo especificamente.

Recomendação apresentada ao usuário (não decidida sozinho): as três features de pico
eram candidatas igualmente limpas; **`acc_dev_from_g_max` foi a escolhida** (mais
simples, sem dependência de atitude).

## Tarefa 3 — gate de motor na água (`GATE_MOTOR_AGUA.md`)

Ancorado na referência de pico (independente de motor, ao contrário da referência
altitude+motor da Tarefa 1, que nos ciclos de água É o próprio instante de queda de
motor — usá-la aqui testaria o motor contra ele mesmo).

| ciclo | 1ª queda abaixo de τu=0.30 | queda sustentada | veredito |
|---|---|---|---|
| log_37_c1 | t+0.08s | t+0.08s | viável |
| log_37_c2 | t+0.04s | t+0.94s | viável |

**Diverge do LDET nativo**: nos mesmos dois ciclos, `LDET.Count` do ArduPilot reseta
repetidamente e nunca sustenta condição de pousado até o desarme (`CLASSIFICACAO_LOGS.md`).
O gate de motor sozinho é mais fraco (mais fácil de satisfazer) que o conjunto de
condições do detector nativo — "motor confirma rápido" aqui **não** equivale a
"assentado" no sentido mais completo que o nativo cobre.

## Tarefa 4 — protótipo de duas etapas (`sweep_impact_settle.csv`, 2240 linhas)

Etapa A = `acc_dev_from_g_max` cruza τ_impact (latch causal). Etapa B = `settle_mode='motor'`
(τu sustentado por T_settle_s), por aprovação da Tarefa 3. Grid: τ_impact∈{1.0…5.0} (7),
τu∈{0.15…0.40} (5), T_settle_s∈{0.3…1.5} (4), W_s∈{0.3…1.2} (4) = 560 combinações × 4 ciclos.

| ciclo | falsos positivos | falsos negativos | latência de land < 2s |
|---|---|---|---|
| log_37_c1 (água) | **560/560 (100%)** | 0/560 | 504/560 (irrelevante — sempre falso positivo) |
| log_37_c2 (água) | 400/560 | 80/560 | 336/560; **80 combos com 0 FP e 0 FN, das quais 56 com latência<2s (mediana 1.5s, melhor caso 0.22s)** |
| log_37_c3 (solo molhado) | 400/560 | 0/560 | 392/560 |
| log_38_c1 (solo limpo) | 240/560 | 0/560 | 224/560 |

**0/560 combinações atingem 0 FP + 0 FN + latência<2s nos DOIS ciclos de água
simultaneamente** — `log_37_c1` dispara falso positivo em toda combinação testada (na
pior, o "pouso" seria declarado 22s antes do toque real, durante voo). Isso não é uma
falha de Etapa B: a causa raiz é a Etapa A (o mesmo achado da Tarefa 2) — o transiente
de impacto real em `log_37_c1` não é maior que outros transientes em voo, então nenhum
τ_impact discrimina.

Comparação suplementar `settle_mode='motor_and_movement'`: também 0 combinações
passam nos dois ciclos de água juntos — esperado, já que a causa é Etapa A, comum aos
dois modos de Etapa B.

## Portões de decisão (Tarefa 5)

| Pergunta | Resposta |
|---|---|
| A feature de impacto separa onde var(az) não separou? | **Sim, parcialmente.** Solo: 40/40 combinações, 0 FP nas 3 features de pico. Água: separa em log_37_c2 (19/20, 0 FP) mas não em log_37_c1 (0/20) — melhoria real sobre var(az) (que não tinha nenhuma combinação limpa em nenhum ciclo), mas não uniforme dentro da própria sessão de água. |
| Existe (τ_impact,τu,T_settle_s,W_s) com 0 FP, 0 FN, latência<2s **nos ciclos de água**? | **Não, não nos dois simultaneamente.** Isolando log_37_c2: sim, 56 combinações (ex.: τ_impact=4.0, τu=0.4, T_settle_s=0.3 → latência de land 0.22s). log_37_c1: nenhuma. |
| Gate de motor viável na água? | **Sim, por medição da Tarefa 3** (cai e sustenta em <1s nos dois ciclos), mas diverge do detector nativo do ArduPilot, que não confirma nos mesmos ciclos — viabilidade condicionada a essa ressalva. |
| Se a Etapa B falhar, apontar para fusão física? | Etapa B não foi o ponto de falha aqui — foi a Etapa A em `log_37_c1` especificamente. O padrão (funciona limpo em 3 dos 4 ciclos, falha total no 4º, dentro da MESMA sessão de água) é evidência a favor de fusão com um sensor de contato físico independente (Plano B) como rede de segurança, não de mais ajuste de parâmetro de IMU — um único ciclo real já mostra um caso em que nenhum τ_impact testado (até 5x o piso de repouso) discriminou.

## Ressalvas obrigatórias

- **Água é UMA sessão, dois ciclos** (`log_37_c1`/`c2`), não duas amostras
  independentes — nunca reportado aqui como "n=2 independente" ou "dois pousos".
- **Solo limpo é `log_38_c1`, n=1.** `log_37_c3` é solo com casco já molhado pelos dois
  toques de água anteriores na mesma sessão — usado só para contraste da assinatura de
  impacto (seco vs. amortecido), nunca como linha de base de assentamento limpo.
- **De-risco offline, não prova.** Validação independente de verdade (vídeo,
  rangefinder, sensor de molhamento) continua reservada para a fase de água
  controlada — nada aqui substitui isso.
- **Circularidade.** A referência da Tarefa 1 (altitude+motor) foi escolhida
  especificamente para não coincidir com a feature de impacto (acelerômetro) sob
  teste nas Tarefas 2 e 4; a referência da Tarefa 3 (motor) usa o pico de
  acelerômetro em vez da de altitude+motor pelo motivo oposto (não testar motor
  contra motor). Concordância offline entre uma referência reimplementada e um
  detector redesenhado não é prova de acerto — é consistência interna do mesmo
  conjunto pequeno de dados.
- **Pico confirma "tocou", não "assentou seguro".** A semântica de desarme depende
  inteiramente da Etapa B, e a Tarefa 3 já mostrou que a confirmação por motor
  diverge do critério mais completo do detector nativo do ArduPilot na água.
