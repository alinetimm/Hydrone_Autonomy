# Classificação água vs solo — por dado, não por nome

Gerado a partir de `log_37_UnknownDate.bin` e `log_38_UnknownDate.bin`
(`ArduCopter V4.6.3 92b0cd78`). Evidência extraída diretamente das mensagens
DataFlash (`LDET`, `ATT`, `BARO`, `IMU`), sem nenhum número escrito à mão além
dos limites de janela declarados abaixo.

## Achado principal: a classificação é POR CICLO, não por arquivo

O enunciado assume "um log é água, outro é solo". Os dados não sustentam essa
divisão no nível de arquivo: `log_37_UnknownDate.bin` contém 3 ciclos
arm→disarm com assinaturas pós-toque **diferentes entre si** — os dois
primeiros parecem água, o terceiro parece solo. `log_38_UnknownDate.bin` (1
ciclo) é consistentemente solo. Reportando por ciclo, como os quatro sinais
pedidos de fato sustentam.

## Evidência lado a lado

### 1. Detector nativo do ArduPilot (`LDET.Count`, o contador de debounce do
land-detector nativo — reseta a 0 sempre que a condição de "pousado" é
interrompida, soma a cada tick em que se mantém)

| ciclo | comportamento do Count nos ~1s antes do desarme |
|---|---|
| log_37_c1 | Sobe a 122, **reseta a 0 duas vezes**, sobe de novo a 72, reseta, sobe a 96 — nunca sustenta até o corte |
| log_37_c2 | Nunca passa de 30; **reseta repetidamente** (30→0→1→...); desarme manual sem o nativo confirmar |
| log_37_c3 | Sobe monotonicamente de 1 a 321 **sem nenhum reset** por 0.8s direto até o desarme |
| log_38_c1 | Sobe monotonicamente de 1 a 394 **sem nenhum reset** por >1.0s direto até o desarme |

Resets repetidos = a condição de "quieto" do detector nativo é interrompida
continuamente (plataforma instável). Rampa limpa e monotônica = parada rígida
sem interrupção.

### 2. Oscilação de atitude (roll/pitch), pré-toque vs pós-toque (`ATT`, graus,
desvio-padrão; janela pós = `[touchdown_ref, t_disarm+3s]`, pré = 5s antes)

| ciclo | roll_std pré | roll_std pós | pitch_std pré | pitch_std pós |
|---|---|---|---|---|
| log_37_c1 | 1.42 | 0.93 | 2.18 | 1.27 |
| log_37_c2 | 1.93 | **3.06** | 0.56 | **3.10** |
| log_37_c3 | 3.14 | **0.28** | 3.19 | **0.30** |
| log_38_c1 | 4.48 | **0.64** | 4.52 | **0.06** |

log_37_c2 tem oscilação **maior** depois do toque que durante o voo — só faz
sentido se a plataforma continua se movendo livremente (flutuação). log_37_c1
cai, mas moderadamente (mantém a mesma ordem de grandeza do voo). log_37_c3 e
log_38_c1 despencam para <10% do valor em voo — parada rígida.

### 3. Decaimento do transiente de impacto (`|Acc|-g|`, m/s², média por janela
após `touchdown_ref`)

| ciclo | [0, 0.5s) | [0.5, 1.5s) | [1.5, 3.0s) | pico de desvio |
|---|---|---|---|---|
| log_37_c1 | 1.331 | 0.462 | 0.558 | 3.62 |
| log_37_c2 | 1.305 | 0.909 | 0.791 | 3.00 |
| log_37_c3 | 0.480 | 0.140 | 0.046 | 2.10 |
| log_38_c1 | 0.202 | 0.070 | 0.068 | 0.69 |

log_37_c1/c2: o resíduo **não decai monotonicamente** para perto de zero — fica
"preso" numa banda de 0.4-0.9 m/s² mesmo 1.5-3s depois do toque (amortecido,
água). log_37_c3/log_38_c1: decaimento rápido e monotônico a <0.15 m/s² —
característico de parada seca contra superfície rígida.

### 4. Plana de altitude (`BARO`, só barômetro disponível — sem `RFND` em
nenhum dos dois logs)

| ciclo | baro_std pós-toque | range pós-toque |
|---|---|---|
| log_37_c1 | 4.18 | 9.42 |
| log_37_c2 | 5.63 | 12.88 |
| log_37_c3 | 3.59 | 8.30 |
| log_38_c1 | 2.03 | 4.71 |

Este sinal sozinho é o menos discriminante dos quatro (todos têm ruído de baro
alto e comparável) — provavelmente dominado por ruído de pressão dinâmica
pós-pouso em todos os casos, não usado como decisivo. log_38_c1 tem o menor
ruído, consistente com o restante da evidência (solo), mas a diferença
absoluta entre os quatro é pequena demais para carregar peso sozinha.

## Veredito por ciclo

| ciclo | veredito | confiança | sinais concordantes |
|---|---|---|---|
| **log_37_c1** | **ÁGUA** | média | LDET reseta 2x; atitude cai só parcialmente; \|Acc\| não decai a zero |
| **log_37_c2** | **ÁGUA** | alta | LDET nunca sustenta; atitude AUMENTA pós-toque; \|Acc\| residual mais alto e menos decaído dos 4 |
| **log_37_c3** | **SOLO** | alta | LDET rampa limpa sem reset; atitude cai a <10% do voo; \|Acc\| decai rápido |
| **log_38_c1** | **SOLO** | alta | mesmo padrão de log_37_c3, ainda mais limpo (menor resíduo de todos) |

3 dos 4 sinais pedidos (nativo, atitude, decaimento de impacto) concordam nos
4 ciclos sem exceção. O quarto (baro) é consistente em direção mas fraco em
magnitude — não muda nenhum veredito, só não é usado como evidência forte
isolada.

## Implicação para as Tarefas 1-4

**Alvo primário (água): log_37_c1 e log_37_c2.** Caso de contraste (solo):
log_37_c3 e log_38_c1. Como o enunciado pede um log-alvo primário no singular
e a Tarefa 3 (gate de motor na água) pede "o log de água", proponho usar os
dois ciclos de água de log_37 juntos (mais amostra, e c1/c2 têm perfis um
pouco diferentes entre si — vale ver se o achado se sustenta nos dois) e
tratar log_37_c3 + log_38_c1 como o conjunto de contraste solo.

Não vejo ambiguidade que exija parar — a evidência converge de forma
consistente por ciclo. O que exige confirmação é só a unidade de análise (por
ciclo, não por arquivo) antes de eu prosseguir com as Tarefas 1-4 usando essa
divisão.
