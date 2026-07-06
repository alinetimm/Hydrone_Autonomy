"""Camada 2 (trabalho futuro): missão multi-agente sobre o BiguaSim (Pier-Harbor)."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='hydrone_bridge_biguasim', executable='biguasim_bridge',
             name='biguasim_bridge', output='screen'),
        Node(package='hydrone_mission', executable='nav_server',
             name='nav_action_server', output='screen'),
        Node(package='hydrone_mission', executable='mission_planner',
             name='fsm_mission_planner', output='screen'),
    ])