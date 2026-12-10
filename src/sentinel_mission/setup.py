from glob import glob
from setuptools import find_packages, setup

package_name = 'sentinel_mission'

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
    maintainer='aozora',
    maintainer_email='aozora@todo.todo',
    description='Explore, Confirm, Return mission: law-checked core, ROS node, SQLite and CSV session log.',
    license='TODO: License declaration',
    entry_points={'console_scripts': ['mission_node = sentinel_mission.mission_node:main']},
)
