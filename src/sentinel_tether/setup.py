from glob import glob
from setuptools import find_packages, setup

package_name = 'sentinel_tether'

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
    description='Estimate of the tether length paid out, from the breadcrumb trail of the mission; silent until a tether is installed.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['tether_node = sentinel_tether.tether_node:main']},
)
