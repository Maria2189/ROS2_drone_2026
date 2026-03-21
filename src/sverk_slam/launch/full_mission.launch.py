"""
launch/full_mission.launch.py

Запускает все ноды пакета sverk_slam в одном процессе через launch:

  ros2 launch sverk_slam full_mission.launch.py

Аргументы командной строки:
  model_path:=<path>   — путь к YOLOv8 .pt файлу (default: yolov8n.pt)
  conf_thresh:=0.45    — порог уверенности YOLO
  fly_height_m:=1.0    — рабочая высота
  use_rviz:=false      — запустить RViz для отладки карты

Ноды:
  slam_node   — строит 2D occupancy grid, публикует /slam/map
  yolo_node   — детектирует orange / cheburashka / cheb_orange
  mission     — frontier exploration + журнал объектов
"""

import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    LogInfo,
    GroupAction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


PKG = 'sverk_slam'


def generate_launch_description():

    pkg_share = get_package_share_directory(PKG)
    default_config = os.path.join(pkg_share, 'config', 'params.yaml')
    default_model  = os.path.join(pkg_share, 'models', 'yolov8n.pt')

    # ── Декларируемые аргументы ────────────────────────────────
    args = [
        DeclareLaunchArgument(
            'config',
            default_value=default_config,
            description='Путь к params.yaml'
        ),
        DeclareLaunchArgument(
            'model_path',
            default_value=default_model,
            description='Путь к весам YOLOv8 (.pt)'
        ),
        DeclareLaunchArgument(
            'conf_thresh',
            default_value='0.45',
            description='Порог уверенности YOLO'
        ),
        DeclareLaunchArgument(
            'fly_height_m',
            default_value='1.0',
            description='Рабочая высота дрона, м'
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='false',
            description='Запустить RViz (только для отладки на ноутбуке)'
        ),
    ]

    cfg  = LaunchConfiguration('config')
    model = LaunchConfiguration('model_path')
    conf  = LaunchConfiguration('conf_thresh')
    height = LaunchConfiguration('fly_height_m')

    # ── Нода: SLAM ─────────────────────────────────────────────
    slam_node = Node(
        package=PKG,
        executable='slam_node',
        name='slam_node',
        output='screen',
        parameters=[
            cfg,
            # Переопределение из аргументов launch если нужно
        ],
        emulate_tty=True,
    )

    # ── Нода: YOLO ─────────────────────────────────────────────
    yolo_node = Node(
        package=PKG,
        executable='yolo_node',
        name='yolo_node',
        output='screen',
        parameters=[
            cfg,
            {
                'model_path':  model,
                'conf_thresh': conf,
            },
        ],
        emulate_tty=True,
    )

    # ── Нода: миссия ───────────────────────────────────────────
    mission_node = Node(
        package=PKG,
        executable='mission',
        name='full_mission',
        output='screen',
        parameters=[
            cfg,
            {
                'fly_height_m': height,
            },
        ],
        emulate_tty=True,
    )

    # ── RViz (опционально, для отладки) ────────────────────────
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        arguments=[
            '-d',
            PathJoinSubstitution([
                FindPackageShare(PKG), 'config', 'slam_debug.rviz'
            ]),
        ],
        output='screen',
    )

    return LaunchDescription(
        args + [
            LogInfo(msg='=== sverk_slam: запуск миссии ==='),
            slam_node,
            yolo_node,
            mission_node,
            rviz_node,
        ]
    )
