from setuptools import find_packages, setup

package_name = 'hydrone_water_sensor'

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
    description='Sensor de contato com a agua: emulacao em simulacao (stub do hardware).',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'water_contact_sim = hydrone_water_sensor.water_contact_sim:main',
            'fusion_detector   = hydrone_water_sensor.fusion_detector:main',
        ],
    },
)
