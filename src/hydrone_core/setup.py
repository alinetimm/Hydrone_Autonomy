from setuptools import find_packages, setup

package_name = 'hydrone_core'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aline',
    maintainer_email='alinetimm1510@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
   entry_points={
        'console_scripts': [
            'ponte = hydrone_core.biguasim_bridge:main',
            'planner = hydrone_core.fsm_mission_planner:main',
            'controlador = hydrone_core.action_server_controlador:main',
            'cinematica = hydrone_core.modelagem_cinematica:main'
        ],
    },
)
