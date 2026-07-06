# Hydrone Mission Stack — FSM + Navegação + Simulação (ROS 2)

Sistema de execução de missão do **HyDrone** em ROS 2, integrando uma máquina de estados finitos (FSM) de alto nível, um servidor de navegação por *Actions*, a modelagem cinemática dos veículos (UAV/USV) e uma ponte com o simulador **BiguaSim** (Unreal Engine 5).

O caso de uso implementado é a missão de inspeção com detecção de boia: o veículo navega (COMMUTE), detecta o alvo via YOLO, voa até a região de interesse (ON_TARGET_ROI) e inicia a fase de descida/operação no alvo (IN_TARGET_POSITION).

## Arquitetura

```
┌─────────────────────┐        Action: NavigateToWaypoint        ┌──────────────────────────┐
│ fsm_mission_planner │ ───────── Goal (x, y, z) ──────────────► │ action_server_controlador │
│  (FSM da missão)    │ ◄──── Feedback (distance_remaining) ──── │  (controlador/navegação)  │
│                     │ ◄──── Result (path_is_done) ──────────── │                          │
└─────────────────────┘                                          └────────────┬─────────────┘
                                                                              │ /UAV_01/odometria
                                                                              │ /USV_01/odometria
┌─────────────────────┐        /cmd_vel, /cmd_motores            ┌────────────▼─────────────┐
│ modelagem_cinematica│ ◄──────────────────────────────────────► │    biguasim_bridge       │
│ (nós dos veículos,  │                                          │ (ponte ROS 2 ↔ BiguaSim/ │
│  6-DOF, 50 Hz)      │                                          │  Unreal Engine 5, 20 Hz) │
└─────────────────────┘                                          └──────────────────────────┘
```

## Conteúdo do repositório

| Arquivo | Descrição |
|---|---|
| `NavigateToWaypoint.action` | Interface de Action do ROS 2. **Goal:** `target_x/y/z` (float64). **Result:** `path_is_done` (bool), `final_x/y/z`. **Feedback:** `distance_remaining`. Deve residir no pacote de interfaces (`hydrone_interfaces/action/`). |
| `fsm_mission_planner.py` | Nó da FSM de missão. Timer a 10 Hz avalia o estado atual e comanda transições: `COMMUTE → ON_TARGET_ROI → IN_TARGET_POSITION → RETURN_HOME`. Envia goals de navegação via `ActionClient` quando a boia é detectada. |
| `action_server_controlador.py` | Nó `ActionServer` que executa a navegação até o waypoint recebido. Publica feedback contínuo de distância e retorna `path_is_done = True` ao entrar na margem de tolerância (0,5 m). Ponto de integração do controlador (PID/MPC). |
| `modelagem_cinematica.py` | Classes dos veículos como nós ROS 2. `VeiculoBase` (abstrata) assina odometria com `ReentrantCallbackGroup` e roda o loop de controle a 50 Hz com `MutuallyExclusiveCallbackGroup`. `Drone` e `Barco` herdam e implementam `calcular_cinematica()` (Newton-Euler / hidrodinâmica de Fossen). |
| `biguasim_bridge.py` | Ponte simulador ↔ ROS 2. Instancia o cenário multi-agente no BiguaSim (`uav0` DjiMatrice + `auv0` no mundo *Pier-Harbor*), avança a física a 20 Hz, publica `nav_msgs/Odometry` dos veículos e traduz comandos `geometry_msgs/Twist` para as abstrações de controle do simulador. |

## Estados da missão (FSM)

| Estado | Descrição | Transição |
|---|---|---|
| `COMMUTE` | Navegação de trânsito; aguarda detecção do alvo pela YOLO | Boia detectada → `ON_TARGET_ROI` |
| `ON_TARGET_ROI` | Voo até a região de interesse via Action de navegação | `path_is_done = True` → `IN_TARGET_POSITION` |
| `IN_TARGET_POSITION` | Fase de operação no alvo (descida/lógica subaquática) | — (em desenvolvimento) |
| `RETURN_HOME` | Retorno à base | — (em desenvolvimento) |

## Tópicos e interfaces ROS 2

| Nome | Tipo | Direção | Descrição |
|---|---|---|---|
| `hydrone/path_to_nearest_point` | Action `NavigateToWaypoint` | FSM → Servidor | Comando de navegação até waypoint |
| `/UAV_01/odometria`, `/USV_01/odometria` | `nav_msgs/Odometry` | Bridge → Controladores | Pose dos veículos vinda do simulador |
| `/UAV_01/cmd_vel`, `/USV_01/cmd_vel` | `geometry_msgs/Twist` | Controladores → Bridge | Comandos de velocidade |
| `/cmd_motores` | `std_msgs/Float32MultiArray` | Controlador → Bridge | Velocidades individuais dos motores (variante single-agent) |

## Requisitos

- Ubuntu 22.04 + **ROS 2 Humble** (ou superior)
- Python 3.10+, `numpy`
- **BiguaSim** instalado e configurado (pacote de cenários `SkyDive`, mundo `Pier-Harbor`)
- Pacote de interfaces `hydrone_interfaces` compilado com o arquivo `.action`

## Instalação

```bash
# No workspace ROS 2
cd ~/hydrone_ws/src
git clone <url-deste-repositorio>

# Compilar as interfaces primeiro, depois o pacote
cd ~/hydrone_ws
colcon build --packages-select hydrone_interfaces
colcon build
source install/setup.bash
```

> **Nota:** o arquivo `NavigateToWaypoint.action` deve ser registrado no `CMakeLists.txt` do pacote `hydrone_interfaces`:
> ```cmake
> rosidl_generate_interfaces(${PROJECT_NAME}
>   "action/NavigateToWaypoint.action"
> )
> ```

## Execução

Em terminais separados (todos com o workspace *sourced*):

```bash
# 1. Ponte com o simulador (requer BiguaSim rodando)
ros2 run hydrone_mission biguasim_bridge

# 2. Servidor de navegação
ros2 run hydrone_mission action_server_controlador

# 3. FSM da missão
ros2 run hydrone_mission fsm_mission_planner
```

Para inspecionar o sistema em execução:

```bash
ros2 action list                          # deve listar hydrone/path_to_nearest_point
ros2 topic echo /UAV_01/odometria         # odometria vinda do simulador
ros2 action send_goal hydrone/path_to_nearest_point \
  hydrone_interfaces/action/NavigateToWaypoint "{target_x: 10.0, target_y: 5.0, target_z: 2.0}"
```

## Estado atual e limitações conhecidas

- **Detecção YOLO é um stub**: `boia_detectada_pela_yolo()` retorna `True` fixo; falta assinar o tópico da câmera/detector.
- **O action server não atualiza a posição**: `posicao_atual` é estática, então o loop de execução não converge sozinho — é necessário integrar a odometria publicada pela bridge (ou simular o deslocamento) antes de testes de ponta a ponta.
- **`calcular_cinematica()` está vazio** em `Drone` e `Barco`; a modelagem 6-DOF será integrada a partir dos modelos validados do projeto.
- **Mapeamento Twist → motores é simplificado** na bridge (throttle uniforme nos 4 motores); serve apenas para validação da comunicação.
- Estados `IN_TARGET_POSITION` e `RETURN_HOME` ainda não implementados.

## Roadmap

- [ ] Fechar o loop odometria (bridge) → action server → FSM
- [ ] Integrar detector YOLO real no estado `COMMUTE`
- [ ] Implementar modelagem 6-DOF nos veículos (Newton-Euler / Fossen)
- [ ] Controlador de trajetória (PID/MPC) no action server
- [ ] Lógica das fases `IN_TARGET_POSITION` e `RETURN_HOME`
- [ ] Launch file unificado (`mission.launch.py`)

## Projeto

Desenvolvido no contexto do **Projeto Hydrone** (FINEP) — Universidade Federal do Rio Grande (FURG).
