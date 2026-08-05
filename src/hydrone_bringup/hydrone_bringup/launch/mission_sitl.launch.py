"""Camada 1 + Camada 2 (Marco A, fase aerea) via ArduPilot SITL.
Pre-req externos: (1) ArduCopter SITL rodando (2) mavproxy encaminhando
para a ponte pymavlink. fsm_maneuver.py (Camada 1, congelada) sobe com
auto_start=False e hover_s=-1.0 (pontos de entrada default-preserving da
Tarefa A, ver FROZEN.md): fica parada em DISARMED ate receber
/hydrone/cmd/start_cycle, e em HOVER ate receber /hydrone/cmd/land, em vez
de ciclar sozinha com parametros fixos. Quem dispara e observa isso e o
adaptador (hydrone_maneuver_adapter), via a Action ExecuteManeuver -- mas o
sequenciamento de manobra em si (arme, GUIDED, NAV_TAKEOFF, convergencia,
pouso) continua sendo feito pela FSM congelada, nao reimplementado."""
from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='hydrone_bridge_ardupilot', executable='ardupilot_bridge',
             name='ardupilot_bridge', output='screen'),
        Node(package='hydrone_maneuver', executable='land_detector',
             name='land_detector', output='screen'),
        Node(package='hydrone_maneuver', executable='fsm_maneuver',
             name='fsm_maneuver', output='screen',
             parameters=[{'target_alt': 2.0, 'hover_s': -1.0, 'auto_start': False}]),
        Node(package='hydrone_maneuver_adapter', executable='maneuver_action_server',
             name='maneuver_action_server', output='screen'),
        Node(package='hydrone_mission', executable='nav_server',
             name='hydrone_nav_server', output='screen'),
        Node(package='hydrone_mission', executable='target_stub',
             name='target_stub', output='screen',
             parameters=[{'detect_after_s': 5.0, 'latency_s': 0.5,
                          'detect_prob': 0.95, 'false_positive_rate': 0.0,
                          'target_x': 10.0, 'target_y': 3.0, 'target_z': 0.0}]),
        Node(package='hydrone_mission', executable='fsm_mission',
             name='fsm_mission', output='screen',
             parameters=[{'commute_x': 10.0, 'commute_y': 0.0, 'commute_z': 2.0,
                          'approach_z': 2.0}]),
        Node(package='hydrone_maneuver', executable='data_logger',
             name='data_logger', output='screen'),
        TimerAction(period=2.0, actions=[
            Node(package='hydrone_mission', executable='mission_logger',
                 name='mission_logger', output='screen'),
        ]),
    ])
