# Hydrone Autonomy

Sistema de supervisão de autonomia do **Projeto Hydrone** (FINEP — FURG), um veículo híbrido aéreo-subaquático (HUAUV) operado em colaboração com uma base móvel de superfície (USV) para inspeção subsea e monitoramento ambiental.

## Arquitetura de duas camadas

O repositório é organizado em duas camadas de autonomia que compartilham o mesmo contrato de mensagens ROS 2 e diferem no backend de simulação/voo:

| Camada | Objetivo | Backend | Estado |
|---|---|---|---|
| **1 — Manobra** | Ciclo autônomo `takeoff → hover → land → disarm` com detecção de pouso em superfície aquática | ArduPilot SITL via pymavlink | **Validado** (30/30 runs, 120 ciclos, ver `hydrone_ws/results/`) |
| **2 — Missão** | Missão multi-agente UAV+USV: trânsito, detecção de alvo, navegação até ROI, retorno | BiguaSim (Unreal Engine 5) | Trabalho futuro |

A separação é física (um pacote por responsabilidade). A Camada 1 compila, testa e roda independente da Camada 2.

## Diagrama

```
         ┌──────────── CAMADA 1 (manobra) ─────────────────────────┐
         │                                                          │
         │  fsm_maneuver ──cmd──► ardupilot_bridge ──► ArduPilot SITL
         │       ▲                    (pymavlink UDP)               │
         │  land_detected                                           │
         │       └── land_detector ◄── /hydrone/imu                 │
         │                          ◄── /hydrone/motor_out          │
         └──────────────────────────────────────────────────────────┘

   hydrone_core ── SustainedGuard, Freshness (guardas compartilhadas)

         ┌──────────── CAMADA 2 (missão / futuro) ─────────────────┐
         │                                                          │
         │  fsm_mission_planner ──Action──► nav_action_server       │
         │  vehicle_base (VeiculoBase / Drone / Barco)              │
         │       ▲                                                  │
         │  odometria ◄──── biguasim_bridge ──► BiguaSim            │
         └──────────────────────────────────────────────────────────┘
```

## Pacotes

```
src/
├── hydrone_interfaces/          # .action compartilhado (NavigateToWaypoint)
├── hydrone_core/                # fsm_base.py (SustainedGuard, Freshness)
│
├── hydrone_maneuver/            # CAMADA 1: fsm_maneuver.py, land_detector.py, data_logger.py
├── hydrone_bridge_ardupilot/    # CAMADA 1: ardupilot_bridge.py (pymavlink)
│
├── hydrone_mission/             # CAMADA 2: fsm_mission_planner, nav_action_server, vehicle_base
├── hydrone_bridge_biguasim/     # CAMADA 2: biguasim_bridge.py
│
└── hydrone_bringup/             # launch/ das duas camadas
```

## Contrato de mensagens (Camada 1)

Toda a supervisão fala mensagens padrão ROS 2. O backend (ArduPilot ou BiguaSim) é uma ponte que traduz esse contrato.

**Ponte → supervisão**

| Tópico | Tipo | Descrição |
|---|---|---|
| `/hydrone/odom` | `nav_msgs/Odometry` | Posição e velocidade local |
| `/hydrone/imu` | `sensor_msgs/Imu` | Aceleração linear + velocidade angular |
| `/hydrone/motor_out` | `std_msgs/Float32MultiArray` | Saída de motor normalizada [0..1] |
| `/hydrone/armed` | `std_msgs/Bool` | Estado de arming |
| `/hydrone/mode` | `std_msgs/String` | Modo de voo (GUIDED, LAND, etc.) |

**Supervisão → ponte**

| Tópico | Tipo | Descrição |
|---|---|---|
| `/hydrone/cmd/arm` | `std_msgs/Bool` | Armar/desarmar |
| `/hydrone/cmd/mode` | `std_msgs/String` | Trocar modo de voo |
| `/hydrone/cmd/takeoff` | `std_msgs/Float32` | Decolar para altitude X |
| `/hydrone/cmd/land` | `std_msgs/Bool` | Comandar pouso |
| `/hydrone/setpoint` | `geometry_msgs/PoseStamped` | Setpoint de posição |

**Detector → FSM**

| Tópico | Tipo | Descrição |
|---|---|---|
| `/hydrone/land_detected` | `std_msgs/Bool` | Flag de pouso detectado |
| `/hydrone/fsm_state` | `std_msgs/String` | Estado atual da FSM (para logging) |

## FSM de manobra (Camada 1)

Forma B: o supervisor ROS 2 comanda o ArduPilot em GUIDED e dispara transições avaliando guardas sobre telemetria.

```
DISARMED → PREFLIGHT → ARMED → TAKEOFF → HOVER → LAND → DISARMED
                                                         ▲
      FAILSAFE ◄── (telemetria obsoleta, de qualquer estado de voo)
```

Guardas parametrizadas: TAKEOFF→HOVER exige `|z − z*| < eps_alt` e `|vz| < delta_vz`, sustentado por `t_settle` (via `SustainedGuard`). LAND→DISARMED usa exclusivamente o `land_detector`.

## Detector de pouso na água

Declara touchdown quando a variância da aceleração vertical numa janela de `N` amostras cai abaixo de `tau_sigma` **e** a saída média dos `n_motors` primeiros canais cai abaixo de `tau_u`, sustentado por `T_d` segundos.

**Parâmetros calibrados (congelados):**

| Parâmetro | Valor | Descrição |
|---|---|---|
| `window_n` | 40 | Amostras na janela deslizante |
| `tau_sigma` | 0.20 | Limiar de variância de az [m²/s⁴] |
| `tau_u` | 0.30 | Limiar de saída de motor [0..1] |
| `t_settle` | 1.0 | Duração sustentada [s] |
| `n_motors` | 4 | Canais ativos (ignora servos inativos) |

## Backend de comunicação

Três backends foram avaliados para a ponte:

| Propriedade | MAVROS | pymavlink | AP_DDS |
|---|---|---|---|
| Protocolo | MAVLink | MAVLink | DDS/XRCE |
| Saída de motor | Sim | Sim | Não (nativo) |
| Estabilidade | Crash* | Estável | Estável |
| Processo extra | Sim | Não | Sim |

\* `std::future_error` em `ros-jazzy-mavros 2.14.0`.

pymavlink foi selecionado por estabilidade e cobertura completa do contrato. A ponte conecta via `udpin:0.0.0.0:14550`.

## Coleta de dados

O nó `data_logger` grava 7 CSVs por execução em `~/hydrone_ws/data/run_YYYYMMDD_HHMMSS/`:

| CSV | Colunas | Taxa |
|---|---|---|
| `odom.csv` | `t, x, y, z, vx, vy, vz` | ~50 Hz |
| `imu.csv` | `t, ax, ay, az, gx, gy, gz` | ~50 Hz |
| `motor_out.csv` | `t, m1, m2, m3, m4` | ~20 Hz |
| `land_det.csv` | `t, detected` | ~20 Hz |
| `armed.csv` | `t, armed` | ~10 Hz |
| `mode.csv` | `t, mode` | ~10 Hz |
| `fsm_transitions.csv` | `t, state` | por evento |

## Requisitos

- Ubuntu 22.04/24.04 + **ROS 2 Jazzy** (ou Humble)
- Python 3.10+, `numpy`, `pymavlink`
- **Camada 1:** ArduPilot SITL (`sim_vehicle.py`)
- **Camada 2:** BiguaSim (cenário SkyDive, mundo Pier-Harbor) + `hydrone_interfaces`

## Build

```bash
cd ~/hydrone_ws

# Interfaces primeiro
colcon build --packages-select hydrone_interfaces

# Camada 1
colcon build --packages-up-to hydrone_maneuver hydrone_bridge_ardupilot hydrone_bringup
source install/setup.bash
```

## Execução (Camada 1)

```bash
# Terminal 1: ArduPilot SITL
cd ~/ardupilot/ArduCopter && sim_vehicle.py --console

# Terminal 2: Supervisão (sempre com ROS_DOMAIN_ID dedicado)
export ROS_DOMAIN_ID=77
source /opt/ros/humble/setup.bash && source ~/hydrone_ws/install/setup.bash
ros2 launch hydrone_bringup maneuver_sitl.launch.py
```

## Validação

- **Tuning set:** 10 runs para calibração de thresholds (~/hydrone_ws/tuning/)
- **Validation set:** 30 runs (2026-07-15), 30/30 SUCCESS, **120 ciclos completos**
  extraídos (exatamente 4/run) — script e dados em `hydrone_ws/scripts/
  run_validation_batch.py` + `analyze_runs.py`, resultados em
  `hydrone_ws/results/` (`fig2_altitude_profile.pdf`, `fig3_detection_signals.pdf`,
  `tab2_timing.csv`, `tab3_detection.csv`, ver `EVIDENCE_MANIFEST.md`)
- Latência touchdown→deteção: **1.449 ± 0.076s** (min 1.317s, max 1.604s, n=120)
- Detecção de pouso a z entre -0.022m e 0.017m em todos os ciclos
- LAND duration: 6.60s ± 0.05s (era 0.1s antes dos fixes)
- u_mean durante hover: ~0.591 (protege corretamente acima de tau_u=0.30)
- Zero ciclos sem detecção, zero desarmes recusados (detector nativo habilitado)

## Bugs corrigidos

1. **QoS incompatível** (`ardupilot_bridge.py`): subscriptions usavam RELIABLE, incompatível com BEST_EFFORT do MAVROS/pymavlink.
2. **Launch files não instalados** (`hydrone_bringup/setup.py`): glob apontava para caminho errado.
3. **Detector latch** (`land_detector.py`): `_detectado` só resetava na borda de arming; corrigido para reset contínuo (nível em vez de latch).
4. **Motor gate diluído** (`land_detector.py`): média de todos os 16 canais de SERVO_OUTPUT_RAW diluía u_mean de ~0.60 para ~0.15; corrigido para usar apenas os primeiros `n_motors` canais.
5. **pymavlink target_component** (`ardupilot_bridge.py`): não populado automaticamente do heartbeat; adicionado explicitamente.

## Limitações conhecidas

- **SITL sem modelo de vibração:** var(az) não separa bem descida de solo; o gate de motor é o discriminante primário. Em hardware real, com vibração mecânica, a variância ganha peso.
- **Desarme real vs. interno:** a FSM transiciona LAND→DISARMED ao detectar pouso; o ArduPilot pode recusar o desarme em certas condições. A FSM não verifica confirmação do comando.
- **Camada 2 com stubs:** YOLO fixa em True, `calcular_cinematica()` vazio, `posicao_atual` estática no action server.

## Estrutura da Camada 2 (missão — trabalho futuro)

| Estado | Descrição | Transição |
|---|---|---|
| `COMMUTE` | Navegação de trânsito; aguarda detecção YOLO | Boia detectada → `ON_TARGET_ROI` |
| `ON_TARGET_ROI` | Voo até ROI via Action de navegação | `path_is_done` → `IN_TARGET_POSITION` |
| `IN_TARGET_POSITION` | Operação no alvo (descida/subaquática) | Em desenvolvimento |
| `RETURN_HOME` | Retorno à base | Em desenvolvimento |

## Projeto

Desenvolvido no contexto do **Projeto Hydrone** (FINEP) — Universidade Federal do Rio Grande (FURG).