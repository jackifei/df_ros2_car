import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_name = 'df_lidar_pkg'

    config_path = os.path.join(
        get_package_share_directory(pkg_name),
        'config',
        'lidar_params.yaml'
    )

    return LaunchDescription([
        # 2D 雷达驱动
        Node(
            package=pkg_name,
            executable='lidar_node',
            name='lidar_node',
            output='screen',
            parameters=[config_path]
        ),

        # 雷达安装方向修正：绕 Z 轴旋转
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='lidar_z_rotation',
            output='screen',
            arguments=[
                '--x', '0',
                '--y', '0',
                '--z', '0',
                '--roll', '0',
                '--pitch', '0',
                '--yaw', '-0.11',           # 180° = pi ≈ 3.14159
                '--frame-id', 'lidar_Link2D',   # URDF 里的雷达安装帧
                '--child-frame-id', 'lidar_Link_sub',  # 旋转后的帧
            ],
        ),
    ])