"""
sverk_slam/launch/full_mission_v2.launch.py

Запускает полный стек миссии:
  1. yolo_node        — детекция объектов (YOLO)
  2. yolo_logger_node — логгирование timestamp + фото объекта
  3. maze_navigator   — автономный облёт лабиринта + посадка на финише

Запуск:
  ros2 launch sverk_slam full_mission_v2.launch.py

  # С параметрами:
  ros2 launch sverk_slam full_mission_v2.launch.py \
      device:=hailo \
      log_dir:=/home/sverk/yolo_logs \
      classes_filter:=cheb_orange,cheburashka

Аргументы:
  config          — путь к params.yaml
  model_path      — путь к весам YOLO (.pt или .hef)
  conf_thresh     — порог уверенности YOLO
  device          — бэкенд YOLO: cpu | hailo
  log_dir         — куда сохранять логи (~/yolo_logs по умолчанию)
  save_full_frame — true: весь кадр, false: только кроп bbox
  classes_filter  — классы через запятую (пусто = все)
  min_conf_log    — минимальная уверенность для записи в лог

Ноды:
  yolo_node        — детекция объектов (YOLO)
  yolo_logger_node — логгирование timestamp + фото объекта
  maze_navigator   — навигация по лабиринту (maze_navigator.py)
"""

import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


PKG = 'sverk_slam'


def generate_launch_description():

    pkg_share      = get_package_share_directory(PKG)
    default_config = os.path.join(pkg_share, 'config', 'params.yaml')
    default_model  = os.path.join(pkg_share, 'models', 'yolov8n.pt')

    # ── Аргументы запуска ────────────────────────────────────────────────────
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

        DeclareLaunchArgument('log_dir',
            default_value=os.path.expanduser('~/yolo_logs'),
            description='Директория для логов YOLO-детекций'),

        DeclareLaunchArgument('save_full_frame',
            default_value='false',
            description='true — весь кадр, false — только кроп bbox'),

        DeclareLaunchArgument('classes_filter',
            default_value='',
            description='Классы для логгирования через запятую (пусто = все)'),

        DeclareLaunchArgument('min_conf_log',
            default_value='0.0',
            description='Минимальная уверенность для записи в лог'),
    ]

    cfg    = LaunchConfiguration('config')
    model  = LaunchConfiguration('model_path')
    conf   = LaunchConfiguration('conf_thresh')
    device = LaunchConfiguration('device')

    # ── Нода YOLO-детектора ─────────────────────────────────────────────────
    yolo_node = Node(
        package=PKG,
        executable='yolo_node',
        name='yolo_node',
        output='screen',
        parameters=[cfg, {
            'log_dir':        LaunchConfiguration('log_dir'),
            'classes_filter': LaunchConfiguration('classes_filter'),
            'min_conf':       LaunchConfiguration('min_conf_log'),
        }],
        emulate_tty=True,
    )

    # ── Нода логгера YOLO ───────────────────────────────────────────────────
    yolo_logger_node = Node(
        package=PKG,
        executable='yolo_logger_node',
        name='yolo_logger_node',
        output='screen',
        parameters=[cfg, {
            'log_dir':         LaunchConfiguration('log_dir'),
            'save_full_frame': LaunchConfiguration('save_full_frame'),
            'classes_filter':  LaunchConfiguration('classes_filter'),
            'min_conf':        LaunchConfiguration('min_conf_log'),
        }],
        emulate_tty=True,
    )

    # ── Нода навигатора лабиринта ────────────────────────────────────────────
    # maze_navigator.py должен лежать в src/sverk_slam/sverk_slam/ рядом с
    # yolo_ros_node.py и yolo_logger_node.py, а также быть прописан как
    # entry_point в setup.py:
    #
    #   'maze_navigator = sverk_slam.maze_navigator:main',
    #
    # После этого пересоберите пакет:
    #   cd ~/sverk_ws && colcon build --packages-select sverk_slam
    maze_navigator_node = Node(
        package=PKG,
        executable='maze_navigator',   # имя из entry_points в setup.py
        name='maze_navigator',
        output='screen',
        emulate_tty=True,
        # Нода запускается после yolo_node — небольшая задержка через
        # launch.actions.TimerAction не нужна, так как maze_navigator
        # сам ждёт 3 с при инициализации (spin_briefly 3.0 с).
    )

    return LaunchDescription(
        args + [
            LogInfo(msg='=== sverk_slam: YOLO + логгер + навигатор лабиринта ==='),
            yolo_node,
            yolo_logger_node,
            maze_navigator_node,
        ]
    )