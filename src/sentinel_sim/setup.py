from glob import glob
from setuptools import find_packages, setup

package_name = 'sentinel_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/web', glob('web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Shade Grown Green Tea',
    maintainer_email='Skyoathzero@users.noreply.github.com',
    description='Seeded 2D maze simulator that stands in for the LiDAR, IMU and base, with a motor mirror and a web viewer.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'sim_node = sentinel_sim.sim_node:main',
        'mirror_node = sentinel_sim.mirror_node:main',
        'viewer_node = sentinel_sim.viewer_node:main',
    ]},
)
