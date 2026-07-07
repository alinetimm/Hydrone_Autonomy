from setuptools import find_packages, setup

package_name = 'hydrone_maneuver'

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
    description='Camada 1: FSM de manobra (Forma B) e detector de pouso na agua.',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'fsm_maneuver  = hydrone_maneuver.fsm_maneuver:main',
            'land_detector = hydrone_maneuver.land_detector:main',
            'data_logger   = hydrone_maneuver.data_logger:main',
        ],
    },
)