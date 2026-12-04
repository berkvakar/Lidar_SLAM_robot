from setuptools import find_packages, setup

package_name = 'my_robot_base'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='berkvakar',
    maintainer_email='berkvakar1@gmail.com',
    description='Motor base hardware: TB6612FNG motor driver and quadrature wheel encoders on Raspberry Pi GPIO, plus bench tests',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'left_motor_test = my_robot_base.left_motor_test:main',
        ],
    },
)
