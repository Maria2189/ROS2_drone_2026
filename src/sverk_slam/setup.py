from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'sverk_slam'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # Регистрация пакета в ament
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Launch-файлы
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        # Конфиги
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
        # Модели YOLO
        (os.path.join('share', package_name, 'models'),
            glob('models/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sverk_team',
    maintainer_email='team@sverk.tech',
    description='SLAM + YOLO + ArUco для дрона Сверх',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'yolo_node        = sverk_slam.yolo_ros_node:main',
            'yolo_logger_node = sverk_slam.yolo_logger_node:main',
            'maze_navigator = sverk_slam.maze_navigator:main',
        ],
    },
    
)