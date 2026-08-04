# Etapa B -- comparacao de criterios de confirmacao de assentamento

Gerado por make_results_settle.py. Ancorado na referencia de toque de pico (touchdown_reference.py, so acelerometro), independente dos tres criterios testados (motor, LDET, atitude) -- nao circular. Este passo NAO detecta toque (migrou para sensor fisico de contato); o toque aqui vem so da referencia.

## B1 (motor) confirma rapido demais?

- log_37_c1: confirma em 1.18s (T_settle_s=1.0, tau_u=0.3), veredito=CONFIRMA
- log_37_c2: confirma em 1.94s (T_settle_s=1.0, tau_u=0.3), veredito=CONFIRMA
- log_37_c3: confirma em 1.06s (T_settle_s=1.0, tau_u=0.3), veredito=CONFIRMA
- log_38_c1: confirma em 1.08s (T_settle_s=1.0, tau_u=0.3), veredito=CONFIRMA

## B2 (LDET nativo) confirma alguma vez na agua?

Nos dois ciclos de agua, todo o grid de T_settle_s testado (nao so 1.0s):

| ciclo | T_settle_s | t_confirma | veredito |
|---|---|---|---|
| log_37_c1 | 0.5 | nunca | NUNCA |
| log_37_c1 | 1.0 | nunca | NUNCA |
| log_37_c1 | 1.5 | nunca | NUNCA |
| log_37_c1 | 2.0 | nunca | NUNCA |
| log_37_c2 | 0.5 | 309.64 | CONFIRMA_RAPIDO |
| log_37_c2 | 1.0 | nunca | NUNCA |
| log_37_c2 | 1.5 | nunca | NUNCA |
| log_37_c2 | 2.0 | nunca | NUNCA |

B2 confirma em 1/8 combinacoes (ciclo, T_settle_s) testadas na agua -- so em janelas curtas o suficiente para caber entre dois resets do LDET.Count por acaso (ver tabela acima), nao porque o veiculo de fato assentou. Em T_settle_s=1.0 (o mesmo usado no restante deste projeto), B2 nunca confirma em nenhum dos dois ciclos de agua -- consistente com CLASSIFICACAO_LOGS.md.

## B3 (atitude em banda) da confirmacao intermediaria?

| ciclo | banda | T_settle_s | t_confirma | latencia | antes do toque? | veredito |
|---|---|---|---|---|---|---|
| log_37_c1 | 10.0deg | 1.0 | 249.42 | 1.28s | False | CONFIRMA |
| log_37_c2 | 10.0deg | 1.0 | 311.92 | 3.14s | False | CONFIRMA |
| log_37_c3 | 10.0deg | 1.0 | 375.22 | 1.36s | False | CONFIRMA |
| log_38_c1 | 10.0deg | 1.0 | 160.37 | 1.28s | False | CONFIRMA |

## Existe (banda, T_settle_s) em B3 que confirma em log_37_c2 e log_38_c1 sem falso positivo em nenhum dos 4 ciclos?

**Sim, 12 combinacao(oes):**

| banda | T_settle_s | latencia maxima (calibracao) |
|---|---|---|
| 15.0deg | 0.5 | 1.54s |
| 20.0deg | 0.5 | 1.54s |
| 15.0deg | 1.0 | 2.14s |
| 20.0deg | 1.0 | 2.14s |
| 10.0deg | 0.5 | 2.54s |
| 15.0deg | 1.5 | 2.54s |
| 20.0deg | 1.5 | 2.54s |
| 10.0deg | 1.0 | 3.14s |
| 15.0deg | 2.0 | 3.14s |
| 20.0deg | 2.0 | 3.14s |
| 10.0deg | 1.5 | 3.54s |
| 10.0deg | 2.0 | 4.04s |

Melhor latencia: banda=15.0deg, T_settle_s=0.5, latencia maxima nos ciclos de calibracao=1.54s.

## Recomendacao (evidencia, nao decisao final)

B3 (atitude em banda) com banda=15.0deg e T_settle_s=0.5 e o candidato com melhor evidencia offline: confirma nos dois casos de calibracao sem falso positivo em nenhum dos 4 ciclos, e por desenho nao exige a estacionaridade total que B2 (nativo) nunca alcanca na agua, nem se baseia so no corte de motor como B1 (que confirma rapido demais e diverge do nativo). Candidato para a fase de agua controlada -- nao conclusao validada (ver ressalvas).

## Ressalvas obrigatorias

- Este passo desenha a Etapa B; NAO valida deteccao de toque (que passou a ser sensor fisico). O toque aqui vem da referencia de pico, nao de um detector.
- log_37_c2 e UM ciclo de agua de UMA sessao (com log_37_c1, minutos de diferenca). O criterio recomendado e candidato para a agua controlada, nao conclusao validada.
- B3 usa atitude do EKF do log (ATT); no veiculo real viria de /hydrone/odom -- fonte diferente, a banda pode precisar de recalibracao.
- Agua = uma sessao, dois ciclos. Solo limpo (log_38_c1) = n=1. log_37_c3 e solo com casco ja molhado -- reportado, nao usado para calibrar.
- Amplitude de oscilacao usa janela CAUSAL (retroativa), nao centrada -- decisao de manter consistencia com o resto do detector causal; uma janela centrada poderia mudar o instante de confirmacao em ate metade da janela (0.5s aqui) e nao foi testada em paralelo.
