import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Get the package share directory
    pkg_dir = get_package_share_directory('px4_local_pose_publisher')

    # Declare launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    publish_rate = LaunchConfiguration('publish_rate', default='10.0')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true'),

        DeclareLaunchArgument(
            'publish_rate',
            default_value='10.0',
            description='Publishing rate in Hz'),

        Node(
            package='px4_local_pose_publisher',
            executable='local_pose_publisher',
            name='px4_local_pose_publisher',
            output='screen',
            parameters=[
                {'publish_rate_hz': publish_rate}
                # use_sim_time устанавливается автоматически ROS 2
            ],
            remappings=[
                # Add any necessary remappings here
            ]
        ),
    ])