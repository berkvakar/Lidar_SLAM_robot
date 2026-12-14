import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'my_robot_base'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='berkvakar',
    maintainer_email='berkvakar1@gmail.com',
    description='Motor base: ROS 2 driver (cmd_vel in, odom + TF out) for a TB6612FNG and quadrature wheel encoders on Raspberry Pi GPIO, plus bench tests',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'motor_test = my_robot_base.motor_test:main',
            'base_driver = my_robot_base.base_driver:main',
        ],
    },
)
