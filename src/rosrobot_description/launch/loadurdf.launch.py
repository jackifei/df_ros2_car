import os

from launch import LaunchDescription                    # launch文件的描述类
from launch.actions import (
    LogInfo,
    OpaqueFunction,
)
from launch_ros.actions import Node                     # 节点启动的描述类
from launch import LaunchDescription                    # launch文件的描述类
from launch.actions import DeclareLaunchArgument , IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, TextSubstitution
from ament_index_python.packages import get_package_share_directory # 查询功能包路径的方法
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution


def load_urdf(context) -> str:
    """从 rosrobot_description 包读取 URDF 文件，展开 $(find ...) 宏。"""
    pkg_share = FindPackageShare('rosrobot_description').perform(context)
    urdf_path = os.path.join(pkg_share, 'urdf', 'ros2ackercar.urdf')

    with open(urdf_path, 'r', encoding='utf-8') as f:
        content = f.read()

    # 展开 $(find rosrobot_description) → 实际安装路径
    content = content.replace('$(find rosrobot_description)', pkg_share)

    print(f'[INFO] URDF 已加载+展开: {urdf_path} ({len(content)} 字符)')
    return content


def generate_launch_description():

    def joy_launch_setup(context):
        robot_desc = load_urdf(context)
        nodes = []
        # ============================================================
        # 1. robot_state_publisher —— URDF + /joint_states → TF
        #    发布 base_link → 各连杆 的 TF 关系 robot_state_publisher 是ros2自带节点包
        # 从 robot_description 参数读取 URDF，解析出关节树
        # 订阅 /joint_states（由 joint_state_publisher 提供）
        # 做正运动学（FK），把每个 link 相对根 link 的变换发布到 /tf 和 /tf_static
        # ============================================================
        print(f"启动加载机器人关节节点发布")
        nodes.append(Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_desc,
                'use_sim_time': False,
            }],
        ))

        # ============================================================
        # 发布静态的发布，以及tf变换   旋转方向，左正右负
        # ============================================================
        # nodes.append(Node(
        #     package='joint_state_publisher',
        #     executable='joint_state_publisher',
        #     name='joint_state_publisher',
        #     output='screen',
        #     parameters=[{
        #         'robot_description': robot_desc,
        #     }],
        # ))
        nodes.append(Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen',
            parameters=[{
                'robot_description': robot_desc,
            }],
        ))

        nodes.append(Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_odom_to_base_footprint',
            output='screen',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',  # 用四元数，最稳
                '--frame-id', 'odom',
                '--child-frame-id', 'base_footprint',  # ← 改成 base_footprint
            ],
        ))


        print(f"启动Rviz2可视化")
        rviz_config = PathJoinSubstitution([
            FindPackageShare('rosrobot_description'),
            'config',
            'odom_display.rviz',
        ]).perform(context)

        nodes.append(Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
            parameters=[{
                'use_sim_time': False,
            }],
        ))
        return nodes

    return LaunchDescription([
        OpaqueFunction(function=joy_launch_setup),
        LogInfo(
            msg='========================================================\n'
                '  系统启动 \n'
                '  🎮 DengFei  2026   文视科技  \n'
                '========================================================',
        ),
    ])
