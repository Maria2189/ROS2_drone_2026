import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # Get package directory
    pkg_dir = get_package_share_directory('px4_local_pose_publisher')

    # Default values
    default_publish_rate = '30.0'  # 30Hz for good responsiveness
    default_use_sim_time = 'false'

    return LaunchDescription([
        DeclareLaunchArgument(
            'publish_rate',
            default_value=default_publish_rate,
            description='Publishing rate in Hz'),
            
        DeclareLaunchArgument(
            'use_sim_time',
            default_value=default_use_sim_time,
            description='Use simulation clock if true'),

        Node(
            package='px4_local_pose_publisher',
            executable='pose_subscriber',
            name='px4_pose_subscriber',
            output='screen',
            parameters=[
                {'publish_rate_hz': LaunchConfiguration('publish_rate')},
                {'use_sim_time': LaunchConfiguration('use_sim_time')}
            ],
            # remappings=[
            #     ('base_link_pose', '/base_link_pose')  # Ensure correct topic name
            # ]
        ),
    ])