"""Camada 1 (artigo): ArduPilot SITL via ponte MAVROS + detector + FSM de manobra.
Pré-req externos: (1) sim_vehicle.py -v ArduCopter  (2) MAVROS conectado ao SITL."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='hydrone_bridge_ardupilot', executable='ardupilot_bridge',
             name='ardupilot_bridge', output='screen'),
        Node(package='hydrone_maneuver', executable='land_detector',
             name='land_detector', output='screen'),
        Node(package='hydrone_maneuver', executable='fsm_maneuver',
             name='fsm_maneuver', output='screen',
             parameters=[{'target_alt': 2.0, 'hover_s': 5.0}]),
        Node(package='hydrone_maneuver', executable='data_logger',
             name='data_logger', output='screen'),
    ])