# Congelamento da Camada 1 (manobra)

## Motivo

Os arquivos listados abaixo são a base de evidência do artigo em submissão:
30 sessões SITL independentes, 120 ciclos completos de arm→disarm, latência
de detecção de pouso touchdown→deteção de **1.449 ± 0.076 s** (min 1.317 s,
max 1.604 s), 0 ciclos sem deteção. Ver `results/EVIDENCE_MANIFEST.md` e
`results/tab2_timing.csv`.

Qualquer alteração de comportamento nesses arquivos invalida esses números
publicados. Congelamento vale a partir do estado verificado abaixo.

## Arquivos congelados

- `src/hydrone_maneuver/hydrone_maneuver/fsm_maneuver.py`
- `src/hydrone_maneuver/hydrone_maneuver/land_detector.py`
- `src/hydrone_maneuver/hydrone_maneuver/data_logger.py`
- `src/hydrone_core/hydrone_core/fsm_base.py`
- `src/hydrone_bridge_ardupilot/hydrone_bridge_ardupilot/ardupilot_bridge.py`

## Baseline verificado

O conjunto de validação (`results/tab2_timing.csv`, dados de 2026-07-15) foi
gerado com o conteúdo desses 5 arquivos tal como existe no commit `0dda998`
(mesmo conteúdo em `eb12e88`, merge de `Ardupilot_Guided` para `master`, e em
`~/hydrone_ws/src`, o workspace onde o SITL de fato roda). Os commits
`500d375` e `6d032f6` (2026-07-15) só adicionam resultados/scripts, não
tocam nesses 5 arquivos.

O commit `baa1ea3` (2026-07-16, "Alterado geração de figuras") introduziu,
sem mencionar no título, lógica de `force_disarm` em `fsm_maneuver.py` e
`ardupilot_bridge.py` — depois da coleta do conjunto de validação, nunca
implantada em `~/hydrone_ws` e com um bug que impedia o nó da ponte de sequer
inicializar (`_force_disarm_cb` definido fora da classe). Essa mudança foi
revertida em 2026-07-22 para restaurar o comportamento validado. O tratamento
de recusa de desarme pelo ArduPilot é responsabilidade do adaptador da
Camada 2 (`hydrone_maneuver_adapter`), não da FSM congelada.

## Regras

1. **Nenhuma edição.** Os 5 arquivos acima não podem ser modificados, nem
   para refatoração, nem para "melhoria", nem para consertar bug aparente.
2. **Única exceção**: adicionar um parâmetro ROS declarado (`declare_parameter`)
   cujo valor padrão reproduza exatamente o comportamento atual. Isso exige
   parar e pedir aprovação explícita antes de editar — nunca fazer
   silenciosamente.
3. **Cópias são permitidas** apenas quando o propósito e o nome do arquivo
   novo forem claramente distintos do original, e o docstring do arquivo
   novo deve citar o arquivo de origem (caminho) e a data da cópia.
4. Qualquer funcionalidade nova que pareça exigir tocar em um arquivo
   congelado deve ser resolvida com um **nó adaptador novo** que observe os
   tópicos existentes, nunca editando o arquivo em si.
5. Ao final de qualquer tarefa que toque código da Camada 2, rodar
   `scripts/regression_maneuver.py`. Falha nesse script indica que a
   integração degradou a Camada 1 — parar e reportar, não seguir adiante.
