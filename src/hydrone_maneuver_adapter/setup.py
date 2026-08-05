from setuptools import find_packages, setup

package_name = 'hydrone_maneuver_adapter'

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
    description='Camada 2: adaptador de manobra, expoe ExecuteManeuver sobre o '
                 'contrato de topicos da Camada 1 sem tocar em hydrone_maneuver.',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'maneuver_action_server = hydrone_maneuver_adapter.maneuver_action_server:main',
        ],
    },
)
