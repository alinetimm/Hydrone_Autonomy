# Tarefa 1 -- referencia de toque altitude+motor vs referencia de pico (sanidade)

Gerado por make_results_impact.py. touchdown_ref_altmotor.py usa CTUN.CRt (climb rate fundido por EKF) + motor_mean, independente da feature de impacto de acelerometro -- ver docstring do modulo para a calibracao que levou a essa escolha (BARO cru e ruidoso demais neste hardware).

| ciclo | superficie | ref. pico (antiga) | ref. alt+motor (nova) | confianca | divergencia | nota |
|---|---|---|---|---|---|---|
| log_37_c1 | agua | 248.138 | 247.518 | low | -0.62s | altitude e motor sustentam separadamente mas com gap grande (5.60s) -- provavel instabilidade (agua) |
| log_37_c2 | agua | 308.778 | 309.718 | low | +0.94s | so motor sustenta ate o desarme -- a outra condicao nunca fecha (provavel casco boiando, sem estabilizar) |
| log_37_c3 | solo_casco_molhado | 373.858 | 373.718 | high | -0.14s | altitude e motor concordam (gap=0.50s) |
| log_38_c1 | solo_limpo | 159.085 | 158.665 | high | -0.42s | altitude e motor concordam (gap=0.20s) |
