from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'yolo'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Если создашь папку launch, раскомментируй строку ниже:
        # (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sverk',
    maintainer_email='sverk@todo.todo',
    description='YOLO detection node for Sverk drone',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # Команда = пакет.файл:функция
            'yolo_detector = yolo.yolo_detection_node:main',
        ],
    },
)