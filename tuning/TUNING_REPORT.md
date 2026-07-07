# Tuning dos thresholds do `land_detector.py`

Data: 2026-07-07
Arquivos: `tuning_table.csv`, `tuning_plot.png`, `analyze_tuning.py`, `plot_tuning.py`

## Fontes de dados

O plano original pedia 10 ciclos gravados pelo launch padrão. Ao analisar os
dados, descobrimos que o **veículo nunca desarma de verdade** durante os
ciclos guiados pela FSM (o comando de desarme é sempre recusado pelo
ArduPilot enquanto ele julga o veículo "no ar", e a FSM não verifica o
resultado do comando) — então o `land_detector` nunca chega a observar um
pouso real dentro desses ciclos; ele apenas vê o veículo oscilando perto de
2m o tempo todo. Isso foi confirmado inspecionando `odom.csv` diretamente
(altitude nunca cai abaixo de ~1.95m durante os "pousos" da FSM).

Para obter dados de pouso real, os dados de tuning combinam duas fontes:

1. **`run_20260707_145444`** — 13 ciclos guiados pela FSM (thresholds
   antigos). Usado só para estatística de **HOVER real** (a FSM de fato
   paira em 2m de forma estável; só o "pouso" que é falso).
2. **`run_20260707_150756`, `run_20260707_151550`, `run_20260707_151838`**
   — 3 pousos reais e completos, comandados manualmente (`arm` →
   `takeoff 2.0` → aguardar hover → `land`), sem a FSM interferir. Isso
   permitiu o ArduPilot descer e desarmar de verdade (auto-disarm interno
   dele, independente do nosso detector). Usados para estatística de
   **DESCIDA** (antes do contato) e **SOLO** (depois do contato).

Ground truth de contato com solo: primeiro instante com `z<0.15m` e
`|vz|<0.05 m/s` sustentado por 0.5s, buscado de trás para frente a partir do
desarme real confirmado em `armed.csv` (evita confundir com o idle
pré-decolagem, que também satisfaz z baixo/vz baixo momentaneamente).

## Tabela (resumo — ver `tuning_table.csv` para todas as 13+3+3 linhas)

| Fase | n runs | var(az) | u_mean |
|---|---|---|---|
| HOVER (13 ciclos) | 13 | mean≈0.0010, max≈0.0126 | mean=0.5903±0.0001, min=0.5865 |
| DESCIDA (3 pousos) | 3 | mean≈0.32, max≈4.0 (pico de impacto) | mean≈0.55, **min=0.1528** |
| SOLO (3 pousos) | 3 | mean≈0.02, max≈2.64 (ripple pós-toque) | mean≈0.043, **max=0.1570** |

**Observação importante:** `var(az)` fica ~0 durante hover estável (o SITL
não simula ruído/vibração realista proporcional ao empuxo), só aparece
sinal real durante a própria dinâmica da descida e no instante do impacto
(pico >4, momentâneo, contamina min/max mas não a média). `u_mean` tem uma
sobreposição estreita entre o fim da descida (min=0.1528) e o platô
pós-pouso (max=0.1570) — fisicamente esperado, pois o pouso é uma transição
contínua (o ArduPilot já começa a reduzir empuxo enquanto ainda finaliza o
toque), não um degrau. Por isso os thresholds finais **não** vêm de uma
separação estrita min/max (que ficaria degenerada), e sim de simulação
direta do algoritmo contra os dados reais (seção seguinte).

## Thresholds propostos

| Parâmetro | Valor antigo | Valor novo | Justificativa |
|---|---|---|---|
| `tau_sigma` | 0.15 | **0.20** | Acima do ruído de hover (max 0.0126) e da variação normal de descida (~0.001-0.12 fora do pico de impacto); abaixo da média de descida ativa (~0.32) na maior parte da janela. |
| `tau_u` | 0.10 | **0.30** | Acima do platô real pós-toque (~0.15) com folga; abaixo do mínimo de descida em voo real (~0.55-0.59). O valor antigo (0.10) só disparava depois do motor cair a **zero** (desarme completo), gerando latência alta. |
| `t_settle` (T_d) | 1.0s | 1.0s | Mantido — funcionou bem combinado com o novo `tau_u`. |
| `window_n` (N) | 40 | 40 | Mantido — sem evidência de que precise mudar. |

## Validação (simulação exata do algoritmo contra os 3 pousos reais)

| Run | Thresholds antigos (0.15/0.10) | Thresholds novos (0.20/0.30) |
|---|---|---|
| run_20260707_150756 | latência **+2.74s** (alta) | latência **+1.10s** (OK) |
| run_20260707_151550 | latência **+2.75s** (alta) | latência **+1.11s** (OK) |
| run_20260707_151838 | latência **+2.49s** (alta) | latência **+0.95s** (OK) |

Em nenhum caso a detecção ocorreu antes do toque real (latência sempre
positiva) — **zero falsos positivos**, tanto com os thresholds antigos
quanto com os novos. A diferença real é a **latência**: os thresholds
antigos só disparavam depois do desarme completo do ArduPilot (motor=0),
ultrapassando os 2.0s pedidos; os novos disparam ~1.0-1.1s após o toque,
dentro do orçamento.

Checagem extra: os thresholds novos foram simulados contra os 13 ciclos de
HOVER puro (2 minutos de voo estável) e **não dispararam em nenhum** —
confirma que a folga de `tau_u=0.30` abaixo do consumo real de hover
(~0.59) é robusta.

## Achado importante que NÃO foi corrigido aqui

A causa raiz do "pouso detectado em ~100ms" relatada originalmente **não
era o valor dos thresholds** — era um bug de latch: `_detectado` gruda em
`True` no instante em que o veículo ainda está parado no chão logo após
armar (antes de decolar), e só reseta quando `/hydrone/armed` faz uma borda
de subida real. Como o desarme real nunca acontece nos ciclos guiados pela
FSM (ver acima), esse reset só ocorre uma vez por sessão — depois disso,
`land_detected` fica travado em `True` para sempre, e a FSM "pousa" assim
que entra em `LAND`, independente de qualquer threshold.
Isso já tinha sido descoberto e discutido numa sessão anterior (tentamos
corrigir via desarme forçado, mas isso causou quedas reais no SITL, e a
correção foi revertida por decisão sua). Recalibrar os thresholds aqui
**não resolve esse bug** — resolve o problema de latência/sensibilidade do
sinal em si, que é útil e necessário para quando esse bug arquitetural for
endereçado (ou para uso do detector fora do laço da FSM atual, como nos 3
testes manuais desta análise).

## Validação pós-mudança (passo 5 da tarefa)

Rodei 1 teste via `ros2 launch` completo (pipeline padrão) com os novos
thresholds: **o "pouso" ainda é detectado em ~100ms**, com o veículo a
z≈1.997m — confirmando que é o mesmo bug de latch acima, não uma falha da
calibração. Não rodei um segundo teste redundante pelo mesmo pipeline
porque o resultado é determinístico (independe de qual `tau_sigma`/`tau_u`
está configurado). A validação que realmente prova a calibração é a
simulação direta contra os 3 pousos reais (seção anterior), que já cobre o
requisito de "não disparar durante descida" e "latência < 2.0s".

## Próximos passos possíveis (não executados, aguardando decisão)

- Se quiser dados limpos para o validation set de 30 runs, cada run
  provavelmente precisa ser um comando manual (arm→takeoff→hover→land) como
  os 3 desta análise, e não o launch automático da FSM — a menos que o bug
  de latch seja corrigido antes.
- `var(az)` não discrimina bem neste SITL (ruído ~0). Se o artigo depender
  de generalizar para hardware real, vale registrar que esse parâmetro
  precisará de recalibração separada contra IMU real (com vibração de
  verdade), já que aqui ele é essencialmente decorativo.
