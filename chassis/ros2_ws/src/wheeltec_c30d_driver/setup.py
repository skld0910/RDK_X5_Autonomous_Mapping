from setuptools import setup
import os
from glob import glob

package_name = 'wheeltec_c30d_driver'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wheeltec_motor_test',
    maintainer_email='user@local',
    description='Minimal ROS2 driver for WHEELTEC C30D chassis',
    license='BSD-2-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'c30d_driver_node = wheeltec_c30d_driver.c30d_driver_node:main',
        ],
    },
)
