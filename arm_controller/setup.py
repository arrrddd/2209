import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'arm_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='arda',
    maintainer_email='ardad.779@gmail.com',
    description='Arm Controller package with Gazebo simulation launch and controller setups',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'gui_trajectory_bridge = arm_controller.gui_trajectory_bridge:main',
            'hall_sensor_simulator_node = arm_controller.hall_sensor_simulator_node:main',
            'usb_connector_simulator_node = arm_controller.usb_connector_simulator_node:main',
        ],
    },
)
