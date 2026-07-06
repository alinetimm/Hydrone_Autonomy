from setuptools import find_packages, setup

package_name = 'hydrone_bridge_biguasim'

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
    description='Camada 2 (futuro): ponte BiguaSim <-> ROS 2.',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'biguasim_bridge = hydrone_bridge_biguasim.biguasim_bridge:main',
        ],
    },
)