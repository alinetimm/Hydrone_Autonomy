# Plano de testes do detector de pouso em água (viabilidade em hardware)

Projeto Hydrone (FINEP/FURG). Documento de planejamento da validação do detector de assentamento em superfície aquática (`land_detector.py`) rumo à aplicação no veículo real.

## Pergunta central

O detector, calibrado e validado em ArduPilot SITL, é aplicável ao hardware do drone ou não? A resposta se constrói por partes, uma por fase, cada uma com critério quantitativo de passa ou não passa.

## Premissa que este plano existe para resolver

O detector é uma conjunção, `var(az) < τσ` e `ū < τu`, sustentada por `T_d`. Em SITL o ruído do acelerômetro é próximo de zero, então `var(az)` fica perto de zero em voo, em descida e no solo. A variância não discrimina. O detector validado nos 120 ciclos é, na prática, um limiar de throttle com uma condição de variância decorativa que está sempre satisfeita.

A latência de 1.449 s e a taxa de 120/120 validam o gate de motor, não o algoritmo de duas portas. No hardware o termo de variância deixa de ser decorativo, e é aí que o comportamento é desconhecido. O SITL, por construção, não responde a pergunta de viabilidade.

Há duas evidências disso já no repositório. O `land_detector.py` usa janela de 40 amostras fixas, que vira duração dependente da taxa do IMU (0.8 s a 50 Hz, outra coisa na taxa real do Pixhawk). E o `process_data.py`, o pipeline offline sobre logs `.BIN` reais, já não usa essa formulação, ele usa variância de `|Acc|` rotacionada ao inercial pela atitude, detrend por baseline, gate de RCOU em PWM e janela em segundos.

## O que muda do SITL para o casco

Vibração real do IMU. Motores girando produzem `var(az)` alta, provavelmente acima de τσ=0.20. Ao cortar o empuxo no toque, cai. No hardware a variância pode virar bom discriminante, mas τσ foi calibrado contra ruído próximo de zero, então quase certamente está errado.

Comportamento do motor sobre água. O gate assume que o ArduCopter corta throttle abaixo de τu=0.30 depois do toque, como no solo. Num veículo de flutuabilidade positiva que boia e balança com onda, a condição de estacionário do detector nativo pode nunca ser satisfeita, os motores seguem corrigindo, `ū` não cai, e o detector nunca dispara. Esse é o modo de falha mais provável, e o mais perigoso, por ser falso negativo.

Movimento induzido por onda. Mesmo com motor cortado, o casco arfa e rola. `var(az)` de onda pode cruzar τσ intermitentemente e quebrar a condição sustentada de 1 s, atrasando ou impedindo a deteção. Em água calma some, em marola vira fator dominante.

Mecânica do contato ar-água. O toque não é parada rígida, é transição para flutuação parcial, o regime de emergência parcial da modelagem. A assinatura inercial difere da do solo, e é a única coisa que o `process_data.py` já mediu em dado real.

## Estrutura em escada de portões

Cada fase responde uma pergunta, tem critério de passa ou não passa, e não começa sem a anterior verde.

| Fase | Pergunta que responde | Custo | Pré-requisito |
|---|---|---|---|
| Teste inicial | O algoritmo separa toque de voo em dado real? A janela precisa de conserto? | Baixo, só dado existente | Logs `.BIN` reais |
| Teste com Pixhawk | A cadeia firmware, MAVLink, ponte, detector fecha em tempo e escala reais? | Médio | Pixhawk + HIL |
| Teste de bancada | `var(az)` é usável neste airframe? Qual o τσ real? | Médio | Veículo montado, amarrado |
| Teste em água controlada | Qual a latência e a taxa de erro contra o toque real na água? | Alto | Veículo + dia de campo |
| Teste autônomo em água | O detector fecha o laço com segurança? | Alto | Fase anterior verde |

A viabilidade se decide na água controlada. Antes dela nenhuma afirmação de viabilidade é honesta. O teste inicial e a bancada de-riscam e podem produzir um não-vai antes de gastar um voo.

---

## Teste inicial (replay offline contra logs reais)

Objetivo. Responder se o algoritmo de duas portas separa toque de voo quando a vibração é real, sem tocar no veículo, usando dado que já existe.

### Restrição de congelamento

O `land_detector.py` é arquivo congelado. O harness de replay não o edita. Ele reimplementa o algoritmo amostra a amostra e prova a equivalência rodando contra pelo menos um log de SITL e reproduzindo os instantes de `land_detected` do nó congelado dentro de 1 amostra. Só depois de provada a equivalência o harness é aplicado aos logs reais. Esse é o mesmo padrão do `simulate_detector` do `analyze_tuning.py`, que já foi validado contra deteções reais.

### Método

Alimentar o algoritmo exato, amostra a amostra, com os logs `.BIN` reais, mais qualquer pouso real em solo disponível. Por log, extrair as séries de `var(az)` e `ū` no tempo, marcar o toque de referência pela fonte independente que o `process_data.py` estabelece (pico de variância de `|Acc|` sob motor ativo, gate de RCOU), e varrer (τσ, τu) procurando combinação que dispara depois do toque e não antes.

Testar também a sensibilidade à janela. Rodar o mesmo detector com janela de 40 amostras fixas e com janela convertida para segundos, na taxa real de cada log, e medir a diferença de latência. Isso quantifica o bug de janela-em-amostras para hardware.

### Saídas

Diretório `results/teste_inicial/`, gerado por script único no padrão `make_results.py`, sem número escrito à mão.

`sweep_thresholds.csv`
```
log_id, tau_sigma, tau_u, t_settle, window_mode, window_val,
n_detections, first_detect_t, touchdown_ref_t, latency_s,
false_pos_before_touchdown, false_neg
```

`regime_stats.csv`, estatística de `var(az)` e `ū` por regime, para ver se as distribuições se separam
```
log_id, regime, n, var_az_min, var_az_max, var_az_mean, var_az_std,
u_mean_min, u_mean_max, u_mean_mean, u_mean_std
```
onde `regime` assume `voo`, `descida`, `pos_toque`.

`window_sensitivity.csv`, o bug de janela quantificado
```
log_id, fs_hz, window_samples, window_seconds, latency_samples_win_s, latency_seconds_win_s, delta_s
```

`series_<log_id>.csv`, uma série por log para as figuras
```
t_rel, az, var_az, u_mean, land_detected_ref, land_detected_replay
```

Figuras por log, `var(az)` e `ū` no tempo com τσ e τu marcados e o toque de referência em t=0, no padrão do `plot_tuning.py`. Histograma de `var(az)` por regime, sobrepondo voo e pós-toque para mostrar se separam.

`docs/teste_inicial/RESULTS.md`, gerado por script, citando exatamente os valores dos CSVs.

### Portões de decisão

| Resultado | Veredito |
|---|---|
| Existe (τσ, τu) com 0 falso positivo, 0 falso negativo e latência menor que 2 s em todos os logs | Vai condicional, recalibrar e seguir para bancada |
| `var(az)` pós-toque não separa de voo (distribuições sobrepostas em `regime_stats.csv`) e o gate de motor sozinho falha na lógica de flutuação | Não-vai para a formulação atual, ativar plano B antes de qualquer fase física |
| A janela de 40 amostras muda a latência em mais de 0.3 s entre 50 Hz e a taxa real (`delta_s` em `window_sensitivity.csv`) | Corrigir para janela em segundos antes de qualquer fase física |

Esta é a fase de maior retorno por hora. Usa dado já pago e pode matar ou salvar a abordagem antes de gastar um voo.

---

## Teste com Pixhawk (hardware-in-the-loop)

Objetivo. Validar a cadeia firmware real, MAVLink, ponte, detector, em tempo e escala reais. Pega bug de taxa, de escala do `motor_out` normalizado e de sincronismo que o SITL puro esconde.

Limite explícito. O HIL alimenta o sensor a partir do simulador, então não traz vibração real. Testa o encanamento, não a física do sinal. Passar aqui não é viabilidade.

### Portões

O `motor_out` chega normalizado em [0,1] com a mesma semântica do SITL. A taxa efetiva do IMU na ponte bate com a esperada. A latência de deteção reproduz a de SITL dentro de 3σ.

---

## Teste de bancada (amarrado, motores reais)

Objetivo. Medir a distribuição real de `var(az)` com motor ligado e desligado no airframe verdadeiro, e recalibrar τσ, sem risco de voo.

### Método

Veículo fixado em estrutura rígida, IMU final na posição final com a vedação final, motores rampados do repouso ao throttle equivalente ao hover e cortados de forma abrupta. Repetir 30 vezes. Registrar `var(az)` e `ū` sincronizados.

### Saídas

Histograma de `var(az)` em repouso, hover-equivalente e corte. O τσ recalibrado sai da separação entre a cauda inferior do hover e a superior do pós-corte. Se as distribuições se tocam, o gate de variância não é usável neste airframe e o veredito volta ao gate de motor sozinho.

### Portões

Existe τσ que separa hover de motor-cortado com margem de pelo menos 3σ de cada lado. A montagem final do IMU não introduz ressonância que ature `var(az)` acima de τσ por mais de `T_d` com motor já cortado.

---

## Teste em água controlada (toques manuais, modo sombra)

Objetivo. Medir latência e falsos positivos ou negativos contra o toque real na água, com o detector rodando mas sem comandar desarme. Só registra. É a fase que decide a viabilidade, porque é a primeira vez que o evento físico de interesse, assentamento na superfície de um casco de flutuabilidade positiva, acontece de verdade.

### Método

Piloto executa pousos manuais na água. O detector roda em sombra, publicando `land_detected` só para log. Verdade de referência por triangulação de três fontes independentes.

Vídeo com marcador de linha d'água e flash de LED disparado no arme, para sincronismo. Rangefinder apontado para baixo, que lê zero no contato. Sensor de condutividade ou de molhamento no casco, que dá o instante binário de contato sem depender do IMU. O sensor de molhamento é a referência mais limpa e evita a circularidade de validar o detector de IMU contra outra métrica de IMU.

Estratificação obrigatória por estado de mar. Água calma, depois marola leve, depois a pior condição operacional plausível. A viabilidade não é um número único, é a faixa de estado de mar em que o detector funciona.

### Saídas

`docs/agua_controlada/tab_latencia.csv`
```
toque_id, estado_mar, t_ref_video, t_ref_rangefinder, t_ref_molhamento,
t_detector, latencia_s, veredito
```
Matriz de confusão de deteção por faixa de estado de mar.

### Portões

| Métrica | Critério de vai |
|---|---|
| Falso negativo em água calma | 0 em pelo menos 20 toques |
| Latência mediana | menor que 2 s, máximo menor que 3 s |
| Falso positivo antes do toque, qualquer estado de mar | 0 |
| Faixa de estado de mar com deteção confiável | documentada e maior ou igual ao previsto na operação |
| Concordância entre as três fontes de referência | dentro de 0.2 s |

Falso positivo antes do toque é reprovação dura em qualquer condição, porque em malha fechada desarma o veículo no ar.

---

## Teste autônomo em água (malha fechada)

Objetivo. Fechar o laço, o detector comanda o desarme. Só depois da água controlada passar.

Progressão de rede sobre solo, depois água rasa com mergulhador de recuperação, depois operacional. O detector fecha o laço via `maneuver_action_server`, com a escalada de desarme e o `DISARM_REFUSED` servindo de rede de segurança caso o gate de motor não caia sobre a água flutuando.

---

## Plano B

Se o teste inicial ou a água controlada reprovarem a formulação atual, a resposta não é ajustar limiar até passar, é reconhecer que deteção de contato por assinatura inercial pode não ser o instrumento certo. As fontes de triangulação da água controlada viram o detector primário. Condutividade no casco dá contato binário barato, pressão ou profundidade confirma imersão. A fusão de contato físico com o gate de motor é provavelmente mais robusta que variância de IMU num casco que boia. O detector inercial vira camada de redundância, e o artigo passa a ser sobre fusão em vez de detector puro.

## Como a viabilidade se resolve, e quando

O teste inicial diz se os parâmetros atuais têm chance no dado real e se a janela precisa de conserto. A bancada diz se `var(az)` é usável no airframe. A água controlada decide, porque é o evento físico real. Antes dela nenhuma afirmação de viabilidade é honesta.
