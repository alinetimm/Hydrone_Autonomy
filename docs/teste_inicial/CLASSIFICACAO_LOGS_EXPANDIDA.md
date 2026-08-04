# Classificacao expandida agua/solo/outro (11 logs, log_30..log_40)

Gerado por make_classificacao_expandida.py a partir de `results/teste_inicial/inventario_ciclos.csv` (Tarefa 1) -- so os ciclos com `eh_voo_real=True`. 3 sinais, operacionalizados a partir de `CLASSIFICACAO_LOGS.md` (Teste Inicial original): LDET nativo (resets na janela pos-toque), oscilacao de atitude (razao std pos/pre-toque, roll e pitch), decaimento do transiente de impacto (residuo medio de \|Acc\|-g em [1.5, 3.0)s pos-toque).

## Checagem de calibracao (4 ciclos ja conhecidos)

| ciclo | esperado | obtido | confianca | ldet | atitude | decaimento | status |
|---|---|---|---|---|---|---|---|
| log_37_c1 | agua | agua | alta | agua | agua | agua | OK |
| log_37_c2 | agua | agua | alta | agua | agua | agua | OK |
| log_37_c3 | solo | solo | alta | solo | solo | solo | OK |
| log_38_c1 | solo | solo | media | agua | solo | solo | OK |

Calibracao OK -- as 3 regras quantitativas reproduzem os 4 veredictos ja estabelecidos a olho no Teste Inicial original.

## Veredito por ciclo novo (voo real, log_30..log_40)

| ciclo | veredito | confianca | ldet | atitude | decaimento |
|---|---|---|---|---|---|
| log_36_c2 | **agua** | media | agua | agua | solo |
| log_36_c7 | **agua** | alta | agua | agua | agua |
| log_37_c1 | **agua** | alta | agua | agua | agua |
| log_37_c3 | **solo** | alta | solo | solo | solo |
| log_38_c1 | **solo** | media | agua | solo | solo |
| log_40_c1 | **solo** | media | indefinido | solo | solo |
| log_40_c4 | **agua** | media | agua | agua | solo |

**4 ciclo(s) classificados agua** entre os 7 ciclos de voo real que passam o filtro da Tarefa 1 (inclui log_37_c1, ja conhecido). Descontando log_37_c1, **3 veredicto(s) agua sao genuinamente novos**: log_36_c2, log_36_c7, log_40_c4.

## Ressalva sobre o filtro de voo real (Tarefa 1) e a amostra classificavel aqui

O filtro dur_s>=8 E excursao_baro_m>=5 (Tarefa 1) **exclui log_37_c2** (dur=4.90s, um toque-d'agua breve ja confirmado agua no Teste Inicial original) e **inclui log_37_c3** (solo com casco ja molhado, nao um dos dois ciclos de agua conhecidos). Ou seja: o conjunto de ciclos `eh_voo_real=True` desta rodada NAO contem os dois ciclos de agua originais juntos -- so log_37_c1. Isso significa que a checagem de sanidade pedida ("log_37 c1/c2 tem que sair agua") so pode ser feita reclassificando log_37_c2 manualmente fora do filtro de voo real (ver tabela de calibracao acima, que inclui os 4 ciclos conhecidos INDEPENDENTE do filtro da Tarefa 1) -- nao pela lista de "ciclo novo" acima. Ver inventario_ciclos.csv para a lista completa com motivo_descarte.
