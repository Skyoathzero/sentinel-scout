from glob import glob
from setuptools import find_packages, setup

package_name = 'sentinel_gas'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test', 'verification']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Shade Grown Green Tea',
    maintainer_email='Skyoathzero@users.noreply.github.com',
    description='MQ-4 gas reading in ppm from the sensor pin of the motor controller; silent until installed and calibrated.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['gas_node = sentinel_gas.gas_node:main']},
)
