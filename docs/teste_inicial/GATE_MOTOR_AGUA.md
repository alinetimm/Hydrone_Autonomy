# Tarefa 3 -- diagnostico do gate de motor NA AGUA

Gerado por make_results_impact.py. Cada ciclo de agua reportado SEPARADAMENTE (log_37 c1 e c2 sao a mesma sessao, minutos de diferenca -- nao agregados aqui, exatamente para ver se o comportamento diverge entre eles).

Ancorado na referencia de PICO (touchdown_reference.py, so acelerometro), nao na referencia altitude+motor da Tarefa 1: nos dois ciclos de agua essa ultima teve confidence=low porque so a propria condicao de motor sustentou (a de altitude nunca fechou) -- ou seja, o instante que ela devolve JA E o instante em que o motor caiu. Usa-la aqui testaria o motor contra ele mesmo. A referencia de pico nao depende de motor_mean para decidir o instante (so o usa para restringir a busca a uma janela com motor ainda ligado), entao serve de ancora independente para esta tarefa especifica.

## log_37_c1
- Amostras de u_mean pos-toque: n=50
- Primeira queda abaixo de tau_u=0.3: em t+0.08s
- Queda SUSTENTADA (nunca mais sobe) a partir de: t+0.08s
- **Veredito (log_37_c1): confirmacao por motor VIAVEL** -- cai e fica baixo em <3s.

## log_37_c2
- Amostras de u_mean pos-toque: n=68
- Primeira queda abaixo de tau_u=0.3: em t+0.04s
- Queda SUSTENTADA (nunca mais sobe) a partir de: t+0.94s
- **Veredito (log_37_c2): confirmacao por motor VIAVEL** -- cai e fica baixo em <3s.

## Concordancia com o LDET nativo (Tarefa 0)
DIVERGE do LDET nativo, e isso e o achado relevante: o gate de motor sozinho (so RCOU) confirma rapido (<1s) nos dois ciclos, mas o LDET nativo do ArduPilot -- que exige mais condicoes simultaneas, nao so motor baixo -- reseta repetidamente sem nunca sustentar ate o desarme nos mesmos dois ciclos (ver CLASSIFICACAO_LOGS.md). Ou seja: o motor sozinho parece um gate mais fraco (mais facil de satisfazer) que o conjunto de condicoes do detector nativo -- o que e esperado, mas significa que "motor confirma rapido" aqui NAO equivale a "o veiculo esta de fato estavel/assentado" no sentido mais completo que o nativo cobre.

## Veredito consolidado
Motor viavel nos dois ciclos de agua -- Etapa B (Tarefa 4) pode usar confirmacao por motor.
