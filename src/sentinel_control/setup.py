from glob import glob
from setuptools import find_packages, setup

package_name = 'sentinel_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/urdf', glob('urdf/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Shade Grown Green Tea',
    maintainer_email='Skyoathzero@users.noreply.github.com',
    description='Base driver for the ESP32 motor controller and the Wemos bench command lesson.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'servo_test = sentinel_control.servo_test:main',
            'base_driver = sentinel_control.base_driver:main',
        ],
    },
)
