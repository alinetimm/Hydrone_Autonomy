# Manifesto de evidências

Gerado em 2026-07-15. Atualizado após a revalidação: o conjunto de 30
runs citado no README foi **executado de verdade nesta data** (não
existia antes — ver seção "O que mudou" abaixo) e todas as figuras/
tabelas de Camada 1 abaixo agora vêm dele.

| Artefato | Script | Fonte de dados | Reivindicação que sustenta | Status |
|---|---|---|---|---|
| `fig_failure_timeline.pdf` | `hydrone_ws/scripts/plot_failure_timeline.py` | `data/run_20260713_105026/{fsm_transitions,land_det,armed,mode}.csv` + `.../native_land_detector_disabled_test/mavlink_ground_truth.log` (teste de 2026-07-13, detector nativo forçado desligado) | Detector próprio funciona sem o firmware; FSM não verifica ACK de desarme (deadlock reproduzido) | ✅ verificado, 100% dado real |
| `fig2_altitude_profile.pdf` | `hydrone_ws/scripts/analyze_runs.py` | `data/run_20260715_*` (30 runs, 2026-07-15, detector nativo padrão/habilitado) | Ciclo completo (takeoff→hover→land), repetível: **120/120 ciclos completos atingiram ~2.0m e desceram a z≈0** | ✅ verificado, 100% dado real |
| `fig3_detection_signals.pdf` | `hydrone_ws/scripts/analyze_runs.py` | idem, ciclo de exemplo `run_20260715_133006` | var(az) e u_mean cruzam os thresholds calibrados (`tau_sigma=0.20`, `tau_u=0.30`) logo após o toque real, deteção ~1.4s depois | ✅ verificado, 100% dado real |
| `tab2_timing.csv` | `hydrone_ws/scripts/analyze_runs.py` | idem | Uma linha por ciclo completo (120 linhas): `t_arm, t_disarm, touchdown_t, detect_t, latency_s, peak_alt_m` | ✅ verificado |
| `tab3_detection.csv` | `hydrone_ws/scripts/analyze_runs.py` | idem | Backend pymavlink: **30/30 runs com sucesso, 120 ciclos completos, latência 1.449±0.076s (min 1.317s, max 1.604s), 0 ciclos sem deteção**. Linha `AP_DDS` marcada `NAO IMPLEMENTADO` (não existe esse backend no repo) | ✅ verificado |
| (referência) `TUNING_REPORT.md` | `tuning/analyze_tuning.py` | `data/run_20260707_145444` (13 ciclos hover, código pré-fix) + `run_20260707_{150756,151550,151838}` (3 pousos manuais) | Escolha de `tau_sigma=0.20`/`tau_u=0.30` (usados no conjunto de validação acima) | ✅ verificado, roda limpo |

## Números reais medidos (30 runs, 2026-07-15, `run_validation_batch.py` + `analyze_runs.py`)

- **30/30 runs bem-sucedidas** (todas com ≥1 ciclo real completo — arm→disarm confirmado em `armed.csv`, não apenas o rótulo `DISARMED` da FSM).
- **120 ciclos completos** (exatamente 4 por run, sem exceção — `100s` de janela por sessão foi suficiente e consistente).
- **Latência touchdown→deteção: 1.449s ± 0.076s** (min 1.317s, max 1.604s, n=120).
- **0 ciclos sem deteção**, **0 desarmes recusados** (diferente do teste de detector desabilitado — aqui o detector nativo está ligado e `ap.land_complete` vira `true` de verdade antes do comando de desarme).
- Altitude de pico em todos os 120 ciclos: 2.02–2.06m (alvo era 2.0m).

## O que mudou desde a checagem anterior

1. **`analyze_runs.py` e `run_validation_batch.py` não existiam** — foram
   escritos nesta sessão (`~/hydrone_ws/scripts/`). `run_validation_batch.py`
   orquestra N sessões independentes de SITL+ROS 2 (cada uma com SITL
   subindo do zero); `analyze_runs.py` segmenta os ciclos usando as
   bordas **reais** de `armed.csv` como fonte de verdade (não o rótulo
   interno da FSM), reaproveitando a mesma `find_touchdown()` do
   `analyze_tuning.py`.
2. **O conjunto de 30 runs citado no README nunca tinha sido executado**
   (confirmado antes desta revalidação: nenhuma pasta `run_*` de 07-08 em
   diante, nenhuma sessão em `~/.ros/log/` nesse período, nenhum backup
   com esses dados). Rodamos de novo agora — ver números acima.
3. O número "1.47±0.08s" citado numa tarefa anterior (nunca encontrado em
   nenhum arquivo do repo ou dos drafts em `~/Downloads/`) ficou muito
   próximo do valor real medido agora (1.449±0.076s) — coincidência
   interessante, mas **não estava verificado antes** e não deve ser citado
   como se tivesse sido; o número correto e agora com procedência real é
   o desta tabela.
4. `fig2_altitude_profile.pdf`/`fig3_detection_signals.pdf` que existiam
   em `~/Downloads/` (10/07) continuam **sem proveniência conhecida** —
   não foram usados nem sobrescritos; os arquivos deste manifesto são
   novos, gerados agora a partir de dado real.
5. `~/Hydrone_Autonomy/src/plot_results.py` (aberto no seu editor,
   ainda não commitado) continua com dado sintético para o failure
   timeline — não foi tocado.

## Ação recomendada no README

O `README.md` do `Hydrone_Autonomy` (commit `8a6c829`) diz "30/30 runs,
**~90 ciclos**" — o número real, agora medido, é **120 ciclos** (4 por
run, não ~3). Vale atualizar o README para citar 120 em vez de ~90, e
linkar `tab3_detection.csv` como fonte, já que agora existe.
