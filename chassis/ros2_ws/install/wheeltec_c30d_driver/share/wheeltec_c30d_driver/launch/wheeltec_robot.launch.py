import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('wheeltec_c30d_driver')
    config = os.path.join(pkg_share, 'config', 'wheeltec_robot.yaml')
    urdf = os.path.join(pkg_share, 'urdf', 'mini_4wd_robot.urdf')

    with open(urdf, 'r', encoding='utf-8') as f:
        robot_description = f.read()

    publish_tf_arg = DeclareLaunchArgument(
        'publish_tf',
        default_value='true',
        description='Publish odom->base_footprint TF from chassis driver (disable for EKF mapping)',
    )
    imu_gz_sign_arg = DeclareLaunchArgument(
        'imu_gz_sign',
        default_value='1.0',
        description='Sign multiplier for IMU gyro Z (+1 or -1)',
    )

    driver_params = [
        config,
        {
            'publish_tf': LaunchConfiguration('publish_tf'),
            'imu_gz_sign': LaunchConfiguration('imu_gz_sign'),
        },
    ]
    chassis_port = os.environ.get('CHASSIS_PORT', '').strip()
    if chassis_port:
        driver_params.append({'usart_port_name': chassis_port})

    return LaunchDescription([
        publish_tf_arg,
        imu_gz_sign_arg,
        Node(
            package='wheeltec_c30d_driver',
            executable='c30d_driver_node',
            name='wheeltec_c30d_driver',
            output='screen',
            parameters=driver_params,
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),
    ])
