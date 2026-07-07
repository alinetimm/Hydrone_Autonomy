import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'hydrone_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob(os.path.join(package_name, 'launch', '*.launch.py'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aline',
    maintainer_email='alinetimm1510@gmail.com',
    description='Launch files das camadas de autonomia do Hydrone.',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={'console_scripts': []},
)