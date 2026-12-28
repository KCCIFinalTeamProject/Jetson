import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'robot_base'

setup(
    name=package_name,
    version='0.3.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jetson',
    maintainer_email='jetson@example.com',
    description='Modular base package: wireless UDP/TCP bridge, twist_mux, OpenCR now, STM32H767ZI SocketCAN later.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'dummy_odom_node = robot_base.dummy_odom_node:main',
            'remote_cmd_bridge = robot_base.remote_cmd_bridge_node:main',
            'stm32_base_node = robot_base.stm32_base_node:main',
            'stm32_can_node = robot_base.stm32_can_node:main',
            'wasd_teleop = robot_base.wasd_teleop_node:main',
        ],
    },
)
