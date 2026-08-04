# Relatorio de funcionamento -- Teste Inicial (fechamento)

Gerado por make_relatorio_funcionamento.py, citando os CSVs em results/teste_inicial/. Fecha a fase offline do Teste Inicial.

## Sumario de encerramento

O Teste Inicial esta fechado. O objetivo era por a prova o detector de pouso em
agua e decidir se ele e aplicavel ao veiculo. A resposta e medida, nao binaria.

O detector de variancia congelado (`var(az)` + gate de motor) esta reprovado:
nao separa voo de pos-toque no dado real.

A feature de impacto redesenhada (`acc_dev_from_g_max`) foi posta a prova em 4
transicoes de meio reais, todas da mesma campanha, todas descidas suaves com
baques de instabilidade antes do corte de motor, que e o modo operacional do
Hydrone. Placar: 1 acerto (`log_36_c2`, confianca media), 2 nao-deteccoes
(`log_37_c1`, `log_36_c7`), 1 falso positivo com o veiculo no ar (`log_37_c2`,
disparo 0.98 s antes do toque, motor em rampa ativa de correcao).

Tres propriedades medidas sustentam o veredito. O limiar de deteccao varia mais
de 9x entre pousos da mesma campanha. A razao sinal-ruido dos 4 pousos forma um
continuo que atravessa a fronteira de deteccao, sem discriminante previo. O
unico acerto aparente extra (`log_37_c2`) era artefato de janela de ruido, some
com a janela natural (SNR = 1.0).

Veredito: a deteccao inercial e insegura como fonte unica de toque na agua no
regime suave de transicao. Nao so perde toques, como pode disparar com o veiculo
no ar, o que num laco fechado desarma o veiculo antes da agua. O sensor fisico
de contato e requisito de seguranca, documentado em
`ARQUITETURA_DETECCAO_TOQUE_FUSAO.md`.

Limites desta fase, mantidos: 4 pousos = 1 campanha, 1 dia, 1 condicao
(consistencia, nao replicacao entre sessoes); referencia de toque e
altitude+motor, nao a independente (video/rangefinder/molhamento), reservada
para a fase de agua controlada; de-risco offline, nao prova. O falso positivo no
ar foi comprovado em 1 pouso pelo sinal de motor, o que desqualifica o detector
como fonte unica de seguranca, mas nao quantifica uma taxa.

Proxima frente: validacao do sensor de profundidade como detector de entrada na
agua, usando os 16 logs ArduSub da mesma campanha (analise separada).

## 1. Sumario executivo

Tres conclusoes, cada uma com o numero real que a sustenta:

1. **`var(az)` + gate de motor congelado esta reprovado**: nenhuma combinacao de
   limiares (τσ, τu) do grid testado (117 combinacoes) atinge 0 falso positivo,
   0 falso negativo e latencia < 2s nos 4 ciclos reais simultaneamente
   (`sweep_thresholds.csv`, 0/117 combinacoes passam).

2. **O toque suave (log_37_c1) gera pico inercial real, mas ele fica escondido no
   proprio ruido de voo, nao por transicao suave sem assinatura**: o pico de
   `|Acc|-g` de log_37_c1 e 7.84 m/s^2 -- MAIOR que o de log_37_c2
   (4.61 m/s^2), o toque "firme" que o detector consegue separar. A
   diferenca esta no limiar calibrado no proprio voo de cada ciclo (Tarefa 2):
   o de log_37_c1 saiu bem acima do proprio pico de toque porque o VOO de c1 teve
   manobras maiores que o toque em si.

3. **B3 (atitude em banda) e o candidato de confirmacao de assentamento**: das
   combinacoes de (banda, T_settle_s) testadas, 12 confirmam nos dois
   casos de calibracao (log_37_c2, log_38_c1) sem falso positivo em nenhum dos 4
   ciclos (`settle_criteria.csv`).

## 2. Metodo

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

## 3. Resultados por eixo

### 3.1 Separabilidade (`var(az)` vs feature de impacto)

Solo (log_37_c3 + log_38_c1): a feature de impacto redesenhada dispara
corretamente em 40/40 combinacoes feature x janela testadas
(`feature_separability.csv`), 0 falso positivo nas 3 features baseadas em pico. `var(az)`
nao tem nenhuma combinacao de limiar limpa em nenhum ciclo (`sweep_thresholds.csv`).

### 3.2 Envelope de energia (SINTETICO -- `sim_energia.csv`)

Piso de deteccao entre pico sintetico de 3.25 m/s^2 (nao dispara) e
3.68 m/s^2 (dispara), contra o limiar fixo calibrado no voo de log_37_c2.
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
toque) em 4.0 graus de amplitude de onda sintetica sobre log_37_c2 (agua),
contra 20.0 graus sobre log_38_c1 (solo) -- o piso quebra bem mais cedo
sobre o ciclo de agua. B1 (motor) nao e afetado pela onda simulada (motor nao
perturbado no modelo). B3 (atitude, banda=15deg) para de confirmar a partir de 10.0
graus (agua) / 12.0 graus (solo) -- comportamento correto: recusa confirmar quando ha
agitacao alem da banda, em vez de confundir balanco de onda com assentamento.

### 3.4 Confirmacao de assentamento (B1/B2/B3)

Na banda=15deg/T_settle_s=0.5 (candidato recomendado, `settle_criteria.csv`):
log_37_c1 confirma em 0.78s, log_37_c2 em
1.54s, log_37_c3 em 0.76s,
log_38_c1 em 0.78s -- todos sem falso positivo. B1 (motor)
confirma sempre mais rapido mas diverge do LDET nativo (Tarefa 3); B2 (LDET nativo)
nunca confirma em nenhum ciclo de agua em T_settle_s>=1.0 (`ETAPA_B_ASSENTAMENTO.md`).

### 3.5 Sensibilidade de janela

A 25Hz real (vs 50Hz nominal SITL), janela fixa de 40 amostras vira 1.6s em vez de
0.8s: log_37_c1 nunca detecta com 40 amostras (`window_sensitivity.csv`,
latency_samples_win_s=nunca); log_37_c3 tem
delta de 0.75s entre as duas janelas.

## 4. Portoes de decisao (tabela do plano, preenchida)

| Criterio | Resultado medido | Passou? |
|---|---|---|
| Existe (τσ,τu) com 0 FP, 0 FN, latencia<2s em todos os ciclos | 0/117 combinacoes | **Nao** |
| Feature de impacto separa onde var(az) nao separou | Solo: sim, limpo. Agua: so em log_37_c2 (mesma sessao de log_37_c1) | **Parcial** |
| Confirmacao de assentamento viavel sem depender so de motor | B3 (atitude em banda) tem candidatos limpos | **Sim, condicional** |
| Deteccao de toque robusta a energia de toque baixa (SINTETICO) | Piso de deteccao proximo do pico real de ambos os ciclos de agua | **Marginal** |
| Deteccao de toque robusta a agitacao pos-toque (SINTETICO) | Quebra a partir de 4 graus de onda sintetica na agua | **Fragil na agua** |
| Janela de 40 amostras muda latencia em >0.3s entre 50Hz e taxa real | Confirmado (log_37_c3, log_38_c1); log_37_c1 nunca detecta com 40 amostras | **Sim, excede** |

## 5. VEREDITO DE ENVELOPE

O detector inercial funciona dentro de um envelope, nao em geral: toque com pico de
`|Acc|-g` acima de aproximadamente **3.7 m/s^2** (piso de deteccao medido em
Sim A, SINTETICO, contra limiar calibrado no voo de log_37_c2), em condicao de mar
abaixo de aproximadamente **4 graus** de amplitude de oscilacao
pos-toque (Sim B, SINTETICO, medido sobre o unico ciclo de agua onde a deteccao
funciona). **NAO funciona de forma confiavel para a transicao suave de meio que e o
caso operacional esperado** -- mesmo quando o pico existe (log_37_c1 tem pico maior
que log_37_c2), o proprio ruido de voo do veiculo pode escondê-lo de um limiar
calibrado localmente, e a fragilidade a agitacao pos-toque (quebra a partir de
4 graus na agua, Secao 3.3) e severa demais para o caso real de pouso em
mar aberto.

A justificativa para a arquitetura de fusao com sensor fisico de contato se apoia em
quatro fatos MEDIDOS, nao em "a transicao suave nao gera assinatura inercial" (a F1
refuta isso -- o pico existe em log_37_c1, so nao se separa do proprio ruido de voo):

1. O limiar inercial de deteccao (P99 calibrado no proprio voo) varia
   **9.16x** entre os dois ciclos de agua da MESMA sessao
   (log_37_c1=31.42, log_37_c2=3.43) -- nao confiavel por construcao
   como fonte unica.
2. O detector de impacto na agua dispara falso positivo a partir de
   ~4 graus de amplitude de onda sintetica (F5) -- fragilidade a
   estado de mar operacional.
3. A confirmacao de assentamento por atitude (B3, banda=15deg) tem margem fina: a
   oscilacao pos-toque de log_37_c2 chega a 13.6 graus (janela causal de
   1s), a **1.4 graus** de encostar na propria banda (F6).
4. Nem um limiar adaptativo CAUSAL (piso de ruido recente, sem olhar o futuro,
   `LIMIAR_ADAPTATIVO.md`) recupera log_37_c1: 0/24 combinacoes de
   (W_base, fator, guarda) testadas disparam apos o toque sem falso positivo no
   voo -- o problema e intrinseco a esta feature neste ciclo, nao um artefato de
   como o limiar estatico foi calibrado.

Isso reforça a decisao ja fechada: a deteccao de toque migra para sensor fisico de
contato (arquitetura de fusao); este detector inercial fica como camada de
redundancia dentro do envelope acima, nao como deteccao primaria.

## 6. Limitacoes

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

## 7. Re-teste com amostra expandida (4 transicoes suaves, mesma campanha)

**Natureza da amostra**: os 4 ciclos de agua abaixo sao TODOS da mesma campanha, mesmo dia, mesma condicao operacional (descida suave passando pela agua). Isto e CONSISTENCIA dentro de uma campanha, NAO replicacao entre sessoes independentes -- nao generaliza para outro estado de mar, outro dia ou outra condicao. O ganho real da expansao sao os 2 ciclos novos de log_36 (c2, c7); log_37 (c1, c2) ja era o par original do Teste Inicial. A amostra de agua dobra de 2 para 4 ciclos, nao de 2 para uma duzia.

| ciclo | confianca (classificacao agua) | limiar por-ciclo (P99 voo) | pico do toque | SNR | separa do ruido? | toque e o maior pico do ciclo? | latencia |
|---|---|---|---|---|---|---|---|
| log_37_c1 | alta | 31.418 | 7.843 | 0.25 | nao | nao | N/A (nao separa) |
| log_37_c2 | confirmada | 3.431 | 4.609 | 1.34 | SIM | SIM | -0.98s |
| log_36_c7 | alta | 3.869 | 2.996 | 0.77 | nao | nao | N/A (nao separa) |
| log_36_c2 | MEDIA | 3.727 | 4.057 | 1.09 | SIM | SIM | 0.04s |

**3a.** 2/4 ciclos separam o pico do toque do proprio ruido de voo (SNR>1, limiar P99 do proprio voo); 2/4 nao separam.

**3b.** Limiar por-ciclo varia entre 3.431 e 31.418 m/s^2 entre os 4 -- razao de **9.16x** ATE dentro da mesma campanha/condicao. Controlar o dia/condicao nao torna o limiar previsivel.

**3c.** Em 2/4 ciclos o toque e o MAIOR pico do ciclo; em 2/4 ha um pico de voo maior que o do toque (o problema de log_37_c1 se repete/nao se repete nos demais, ver tabela acima).

**3d.** Latencia nos ciclos onde separa: log_37_c2=-0.98s, log_36_c2=0.04s (t_disparo - touchdown_ref; negativo = dispara antes do assentamento medido por altitude+motor, fisicamente esperado, ver check_firing() em make_results_impact.py).

### 7.1 Verificacao pontual: o disparo de log_37_c2 e falso positivo no ar, nao acerto na agua

A latencia negativa de log_37_c2 (-0.98s, disparo ANTES do touchdown_ref) motivou uma checagem dedicada
(`make_f10_verificacao_c2.py`, mesmo harness da Tarefa 3, Figura F10): perto da agua ha um TREM de baques
de instabilidade (visivel no \|Acc\|-g cru, F10) antes dos motores desligarem, e o toque em si nao e
necessariamente o maior baque desse trem. Duas evidencias, ambas do harness:

1. **Sinal de motor no instante do disparo**: em t_fire=308.737s o motor esta EM 0.268 e SUBINDO para um
   pico de correcao de 0.596 em t=309.418s (+0.68s depois) -- so DEPOIS o motor cai e sustenta o patamar
   baixo e constante (~0.265) que ancora t_ref=309.718s ate o desarme. Ou seja, t_fire cai durante uma
   rampa ATIVA de correcao do motor, nao no patamar assentado que a propria referencia altitude+motor usa
   para definir "toque". BARO nao serve de arbitro aqui (deriva continua ja documentada em
   `touchdown_ref_altmotor.py`) e CRt fica dentro da propria banda de ruido nos tres instantes (t_fire,
   t_ref, t_disarme) -- nenhuma descida forte detectavel por CRt nesta janela de 4.9s.
2. **Robustez do limiar**: com a janela de voo PADRAO da Tarefa 3 (t_arme+2.0s ate t_ref-1.0s, n=25
   amostras), o disparo sobrevive a P95/P99/P99.5 (limiar identico nos tres, 3.431). Mas com uma janela de
   voo MAIS AMPLA e mais natural (toda amostra entre t_arme e t_ref, sem excluir a propria janela de 1s
   que contem o pico que dispara -- o que uma checagem independente faria por padrao), o limiar em
   qualquer um dos 3 percentis EMPATA EXATAMENTE com o pico do toque (SNR=1.000) e o disparo desaparece.
   Isso reproduz a checagem independente da usuaria e mostra que a "separacao" de c2 na Tarefa 3 depende
   inteiramente de uma escolha metodologica especifica (excluir REGIME_GAP_S=1s antes de t_ref do calculo
   do limiar), nao de uma folga real de sinal-ruido.

**Conclusao**: o disparo de log_37_c2 e melhor lido como um FALSO POSITIVO sobre um baque de instabilidade
pre-toque (veiculo ainda reagindo/instavel no ar), nao um acerto no toque na agua. A chamada se apoia no
sinal de motor (mesmo tipo de sinal que a propria referencia usa) e na fragilidade do limiar -- nao ha
confirmacao independente limpa de altitude (BARO nao confiavel, CRt inconclusivo nesta janela curta), o que
fica registrado como limite desta verificacao.

**VEREDITO REVISADO:** contando log_37_c2 como falso positivo (nao acerto), o placar real nas 4 transicoes
suaves da mesma campanha e **1 acerto (log_36_c2, +0.04s, confianca MEDIA), 2 nao-deteccoes (log_37_c1,
log_36_c7) e 1 FALSO POSITIVO no ar (log_37_c2)**. Isso ENDURECE a nao-viabilidade medida na Secao 5: o
detector inercial nao so perde toques reais, como pode disparar sobre instabilidade em pleno ar antes do
veiculo alcancar a agua -- reforca, e nao apenas mantem, a decisao de migrar a deteccao de toque para
sensor fisico de contato. O placar bruto da tabela acima (2/4 separam pela definicao padrao do harness) fica
mantido como o numero literal da Tarefa 3; esta secao registra a leitura fisica mais provavel por cima dele.

**Ressalvas obrigatorias**: 4 ciclos = 1 campanha / 1 dia / 1 condicao -- consistencia, nao replicacao entre sessoes; NAO generaliza para outro estado de mar. log_36_c2 entra com confianca MEDIA na classificacao agua/solo da Tarefa 2 (o sinal de decaimento do transiente apontou solo; os sinais de LDET e atitude apontaram agua) -- qualquer leitura deste ciclo deve carregar essa ressalva. A referencia de toque ainda e altitude+motor (`touchdown_ref_altmotor.py`), nao uma fonte independente no nivel de video/rangefinder/sensor de molhamento -- essas ficam para a agua controlada. De-risco offline, nao prova.

## 8. Indice de figuras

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
| F8_picos_pouso_vs_ruido_log_37_c1.pdf (principal) / _c2.pdf (contraste) | Todos os picos locais de \|Acc\|-g circulados, o do pouso (referencia altitude+motor) destacado em vermelho. Em c1 o maior pico inercial do ciclo (~31 m/s^2 de desvio de g, transiente de voo em t~224s) NAO e o pouso (~7.8 m/s^2, t~247.4s) -- ilustra por que um detector por amplitude falha nesse ciclo. c2 e o contraste onde o pico do pouso e de fato o maior. |
| F9_sobreposicao_4_transicoes.pdf | Sobreposicao das 4 transicoes suaves de agua (MESMA campanha, mesmo dia) alinhadas no touchdown_ref, com o limiar por-ciclo (P99 do proprio voo) marcado em cada uma. log_37_c1 e log_36_c7 ficam abaixo do proprio limiar no toque (nao separam); log_37_c2 e log_36_c2 ficam perto/acima (separam) -- mostra que a fronteira de deteccao passa DENTRO do regime suave, nao entre "suave" e "firme". log_36_c2 (confianca MEDIA) em estilo tracejado distinto. |
| F10_c2_verificacao_latencia.pdf | Verificacao pontual (Secao 7.1): ultimos ~4s de log_37_c2, \|Acc\|-g cru mostrando o trem de baques de instabilidade perto da agua, feature+limiar, e motor_mean num painel abaixo. t_fire cai num baque isolado, ANTES da rampa de correcao do motor que so assenta no patamar baixo em t_ref -- evidencia de que o disparo e falso positivo no ar, nao o toque na agua. |
