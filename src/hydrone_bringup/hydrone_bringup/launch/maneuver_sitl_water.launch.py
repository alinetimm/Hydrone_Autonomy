"""Camada 1 com o SENSOR DE CONTATO COM A AGUA emulado no lugar do detector inercial.

Copia de maneuver_sitl.launch.py (2026-08-05), com duas diferencas:

1. Sobe `water_contact_sim` (hydrone_water_sensor), que publica
   `/hydrone/water_contact` a partir da altura de `/hydrone/odom`.
2. Sobe `fusion_detector`, que separa toque (Etapa A) de assentamento
   (Etapa B) e publica `/hydrone/touchdown` e `/hydrone/settled`.
3. A FSM congelada passa a decidir por `/hydrone/settled`, via REMAP da sua
   assinatura de `/hydrone/land_detected`. Remap e configuracao de launch,
   nao edicao -- `fsm_maneuver.py` fica byte-a-byte identico, como exige o
   FROZEN.md (regra 1; regra 4 resolve o resto com no novo).

   ATENCAO: ligar `/hydrone/water_contact` DIRETO na FSM nao funciona --
   medido em 2026-08-05, o desarme comandado no instante do toque e recusado
   pelo ArduPilot e o veiculo nunca desarma. E por isso que a Etapa B existe.

O `land_detector` congelado continua subindo e publicando normalmente em
`/hydrone/land_detected`, agora sem ninguem decidindo por ele. Isso e de
proposito: o `data_logger` (tambem congelado) segue gravando `land_det.csv`,
entao cada corrida produz de graca a comparacao lado a lado entre o que o
detector inercial teria dito e o que o sensor de contato disse.

Pre-req externos: (1) sim_vehicle.py -v ArduCopter  (2) MAVROS conectado ao SITL.

LIMITE: o SITL nao tem agua -- ver docstring de water_contact_sim.py. Isto
exercita encanamento e logica, nao detecao fisica.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Default = MAVProxy repassando (sim_vehicle.py padrao). Com
    # `sim_vehicle.py --no-mavproxy`, use tcp:127.0.0.1:5760.
    fcu_url = LaunchConfiguration('fcu_url')
    return LaunchDescription([
        DeclareLaunchArgument('fcu_url', default_value='udpin:0.0.0.0:14550'),
        DeclareLaunchArgument('t_settle', default_value='2.0'),
        # z_agua NAO pode ser 0.0: no SITL o veiculo repousa em z=+0.016 e o
        # toque so encosta em z=+0.0018 (medido 2026-08-05), entao o plano em
        # zero produz FALSO NEGATIVO -- o sensor nunca molha. 0.05 corresponde
        # ao pad do sensor a 5cm acima do ponto mais baixo do casco: ele fica
        # submerso quando o veiculo assenta na linha d'agua.
        DeclareLaunchArgument('z_agua', default_value='0.05'),
        Node(package='hydrone_bridge_ardupilot', executable='ardupilot_bridge',
             name='ardupilot_bridge', output='screen',
             parameters=[{'fcu_url': fcu_url}]),
        Node(package='hydrone_water_sensor', executable='water_contact_sim',
             name='water_contact_sim', output='screen',
             parameters=[{'z_agua': LaunchConfiguration('z_agua'),
                          'z_offset_sensor': 0.0}]),
        Node(package='hydrone_water_sensor', executable='fusion_detector',
             name='fusion_detector', output='screen',
             parameters=[{'tau_u': 0.30, 'banda_graus': 15.0,
                          't_settle': LaunchConfiguration('t_settle')}]),
        Node(package='hydrone_maneuver', executable='land_detector',
             name='land_detector', output='screen'),
        Node(package='hydrone_maneuver', executable='fsm_maneuver',
             name='fsm_maneuver', output='screen',
             parameters=[{'target_alt': 2.0, 'hover_s': 5.0}],
             remappings=[('/hydrone/land_detected', '/hydrone/settled')]),
        Node(package='hydrone_maneuver', executable='data_logger',
             name='data_logger', output='screen'),
    ])
