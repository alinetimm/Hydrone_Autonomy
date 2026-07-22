from setuptools import find_packages, setup

package_name = 'hydrone_mission'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aline',
    maintainer_email='alinetimm1510@gmail.com',
    description='Camada 2: FSM de missao (Marco A, fase aerea), nav server, '
                 'target stub e mission logger.',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'fsm_mission     = hydrone_mission.fsm_mission:main',
            'nav_server      = hydrone_mission.nav_action_server:main',
            'target_stub     = hydrone_mission.target_stub:main',
            'mission_logger  = hydrone_mission.mission_logger:main',
            'fleet           = hydrone_mission.vehicle_base:main',
        ],
    },
)
