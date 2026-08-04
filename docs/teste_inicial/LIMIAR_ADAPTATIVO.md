# Limiar adaptativo CAUSAL -- fecha a brecha da F1 (log_37_c1)

Gerado por make_results_adaptive.py, lendo so `results/teste_inicial/adaptive_threshold.csv` (nenhum numero escrito a mao). Grid causal: W_base in [2.0, 4.0, 8.0]s, fator in [3, 5, 8, 12], guarda in [0.5, 1.0]s (24 combinacoes por ciclo). Feature: acc_dev_from_g_max, janela propria fixa em 0.5s (mesma usada no resto do projeto).

## Existe (W_base, fator, guarda) CAUSAL que recupera log_37_c1 (dispara apos o toque, 0 falso positivo no voo)?

**Nao.** Nenhuma das 24 combinacoes causais do grid dispara apos o toque de log_37_c1 sem falso positivo no voo ao mesmo tempo.

- Combinacoes que disparam apos o toque (com ou sem FP): 16/24
- Combinacoes com falso positivo em algum ponto do voo: 24/24
- Combinacoes com falso positivo especificamente no maior transiente de voo de c1 (o de ~41 m/s^2 perto de t~224s, ver touchdown_reference.py): 24/24

## Contraste NAO-causal (base = voo inteiro, "olha o futuro")

Nenhuma combinacao NAO-causal recupera c1 tambem -- ver leitura na conclusao.

## O que o mesmo ajuste faz nos outros 3 ciclos?

Por ciclo, melhor combinacao causal (menor latencia entre as com veredito SUCESSO; "nenhuma" se nao houver):

| ciclo | superficie | melhor causal (W_base/fator/guarda) | latencia | combinacoes SUCESSO / total |
|---|---|---|---|---|
| log_37_c1 | agua | nenhuma | N/A | 0/24 |
| log_37_c2 | agua | 2.0s / 8x / 1.0s | -0.98s | 3/24 |
| log_37_c3 | solo_casco_molhado | 2.0s / 5x / 0.5s | -0.50s | 18/24 |
| log_38_c1 | solo_limpo | 2.0s / 3x / 0.5s | -0.22s | 24/24 |

## Conclusao

O limiar adaptativo causal **NAO recupera** log_37_c1 dentro do grid testado: nenhuma combinacao dispara apos o toque sem tambem falso-disparar em algum ponto do voo (tipicamente no proprio transiente de ~41 m/s^2 do meio do voo -- ver coluna fp_no_transiente_meio_voo_c1). Diferenca do resultado estatico da Tarefa 2: nao e so o NIVEL do piso de ruido que atrapalha, e que o MAIOR transiente do ciclo esta DENTRO do voo, nao no toque -- reduzir a janela de estimativa do piso (causal, recente) nao empurra esse transiente para fora da propria distribuicao de base o suficiente para separar do pico de toque, porque os dois tem magnitude proxima. Isso e evidencia de que o problema e INTRINSECO a esta feature neste ciclo (razao sinal-ruido de voo vs toque desfavoravel por natureza do proprio voo de c1), nao um artefato de como o limiar estatico da Tarefa 2 foi calibrado.

## Ressalvas

- Referencia de toque: `touchdown_ref_altmotor.py` (mesma usada na Tarefa 2, a que produziu o achado original de 31.42 vs 3.43) -- nao a referencia de pico usada em F1/Tarefa 3.
- Janela da propria feature fixa em 0.5s (nao variada nesta passada); so o piso de ruido (W_base/fator/guarda) e varrido.
- Piso estimado por percentil 95 causal (nao media+k*desvio) -- ver docstring de `adaptive_threshold.py`.
- Agua = uma sessao, dois ciclos (log_37_c1/c2). Solo limpo = log_38_c1, n=1. log_37_c3 = solo com casco ja molhado.
