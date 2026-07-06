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
    description='Camada 2 (futuro): FSM de missao multi-agente, nav server e frota.',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'mission_planner = hydrone_mission.fsm_mission_planner:main',
            'nav_server      = hydrone_mission.nav_action_server:main',
            'fleet           = hydrone_mission.vehicle_base:main',
        ],
    },
)