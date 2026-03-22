"""
sverk_slam/launch/full_mission_v2.launch.py

Полный лаунч пакета sverk_slam (актуальная версия).
full_mission.launch.py — устарел, используйте этот файл.

Запуск:
  ros2 launch sverk_slam full_mission_v2.launch.py

  # С параметрами:
  ros2 launch sverk_slam full_mission_v2.launch.py \
      device:=hailo \
      log_dir:=/mnt/logs/yolo \
      classes_filter:=cheb_orange,cheburashka \
      use_rviz:=true

Аргументы:
  config          — путь к params.yaml
  model_path      — путь к весам YOLO (.pt или .hef)
  conf_thresh     — порог уверенности YOLO
  fly_height_m    — рабочая высота дрона, м
  device          — бэкенд YOLO: cpu | hailo
  log_dir         — куда сохранять логи детекций (~/yolo_logs по умолчанию)
  save_full_frame — true: сохранять весь кадр, false: только кроп
  classes_filter  — через запятую: классы для логгирования (пусто = все)
  markers_map_file— карта ArUco-меток
  min_markers     — минимум меток для публикации ArUco-координат
  use_rviz        — запустить RViz

Ноды:
  yolo_node                — детекция объектов (YOLO)
  yolo_logger_node         — логгирование timestamp + фото
  aruco_coord_publisher    — координаты по ArUco-меткам
  mission                  — основная миссия
"""

import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    LogInfo,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


PKG = 'sverk_slam'


def generate_launch_description():

    pkg_share      = get_package_share_directory(PKG)
    default_config = os.path.join(pkg_share, 'config', 'params.yaml')
    default_model  = os.path.join(pkg_share, 'models', 'yolov8n.pt')
    default_map    = os.path.join(
        get_package_share_directory('aruco_det_loc'),
        '..', '..', '..', '..',  # выход в workspace
        'src', 'sverk_drone', 'odometry', 'aruco', 'aruco_map', 'config', 'markers.txt'
    )

    # ── Декларируемые аргументы ────────────────────────────────
    args = [
        DeclareLaunchArgument('config',
            default_value=default_config,
            description='Путь к params.yaml'),

        DeclareLaunchArgument('model_path',
            default_value=default_model,
            description='Путь к весам YOLOv8 (.pt или .hef)'),

        DeclareLaunchArgument('conf_thresh',
            default_value='0.45',
            description='Порог уверенности YOLO'),

        DeclareLaunchArgument('device',
            default_value='cpu',
            description='Бэкенд YOLO: cpu | hailo'),

        DeclareLaunchArgument('fly_height_m',
            default_value='1.0',
            description='Рабочая высота дрона, м'),

        # YOLO-logger параметры
        DeclareLaunchArgument('log_dir',
            default_value=os.path.expanduser('~/yolo_logs'),
            description='Директория для логов YOLO-детекций'),

        DeclareLaunchArgument('save_full_frame',
            default_value='false',
            description='Сохранять весь кадр (true) или только кроп (false)'),

        DeclareLaunchArgument('classes_filter',
            default_value='',
            description='Классы для логгирования через запятую (пусто = все)'),

        DeclareLaunchArgument('min_conf_log',
            default_value='0.0',
            description='Минимальная уверенность для записи в лог'),

        # ArUco координаты
        DeclareLaunchArgument('markers_map_file',
            default_value=default_map,
            description='Карта ArUco-меток (markers.txt)'),

        DeclareLaunchArgument('min_markers',
            default_value='1',
            description='Минимум видимых меток для публикации координат'),

        # RViz
        DeclareLaunchArgument('use_rviz',
            default_value='false',
            description='Запустить RViz (только для отладки)'),
    ]

    cfg    = LaunchConfiguration('config')
    model  = LaunchConfiguration('model_path')
    conf   = LaunchConfiguration('conf_thresh')
    height = LaunchConfiguration('fly_height_m')
    device = LaunchConfiguration('device')

    # ── Нода: YOLO-детектор ───────────────────────────────────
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
                'device':      device,
            },
        ],
        emulate_tty=True,
    )

    # ── Нода: YOLO-логгер ──────────────────────────────────────
    yolo_logger_node = Node(
        package=PKG,
        executable='yolo_logger_node',
        name='yolo_logger_node',
        output='screen',
        parameters=[
            cfg,
            {
                'log_dir':         LaunchConfiguration('log_dir'),
                'save_full_frame': LaunchConfiguration('save_full_frame'),
                'classes_filter':  LaunchConfiguration('classes_filter'),
                'min_conf':        LaunchConfiguration('min_conf_log'),
            },
        ],
        emulate_tty=True,
    )

    # ── Нода: ArUco координаты ────────────────────────────────
    aruco_coord_node = Node(
        package=PKG,
        executable='aruco_coord_publisher',
        name='aruco_coord_publisher',
        output='screen',
        parameters=[
            cfg,
            {
                'markers_map_file': LaunchConfiguration('markers_map_file'),
                'min_markers':      LaunchConfiguration('min_markers'),
            },
        ],
        emulate_tty=True,
    )

    # ── Нода: Основная миссия ─────────────────────────────────
    mission_node = Node(
        package=PKG,
        executable='mission',
        name='full_mission',
        output='screen',
        parameters=[
            cfg,
            {'fly_height_m': height},
        ],
        emulate_tty=True,
    )

    # ── RViz (опционально) ────────────────────────────────────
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
            LogInfo(msg='=== sverk_slam v2: запуск полной миссии ==='),
            yolo_node,
            yolo_logger_node,
            aruco_coord_node,
            mission_node,
            rviz_node,
        ]
    )
