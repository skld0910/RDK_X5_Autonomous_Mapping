from setuptools import setup

package_name = 'ydlidar_x3_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='rdk',
    maintainer_email='rdk@local',
    description='YDLIDAR X3 compact packet bridge for RDK X5',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'x3_scan_node = ydlidar_x3_bridge.x3_scan_node:main',
        ],
    },
)
