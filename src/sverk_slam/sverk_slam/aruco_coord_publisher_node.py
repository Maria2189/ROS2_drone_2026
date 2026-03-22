"""
sverk_slam/aruco_coord_publisher_node.py

Публикует координаты дрона, вычисленные по ArUco-меткам.

Алгоритм:
  1. Подписывается на /aruco/markers (aruco_det_loc/MarkerArray)
     — каждый маркер содержит id + pose в системе отсчёта камеры.
  2. Загружает карту меток из файла (формат markers.txt из aruco_map):
       <id>  <x_m>  <y_m>  <z_m>  <размер_м>
  3. По наблюдаемым меткам вычисляет позицию камеры (→ дрона) в системе поля
     методом PnP (cv2.solvePnP) или усреднением, если меток ≥ 1.
  4. Публикует:
       /aruco_pose/local   (geometry_msgs/PoseStamped)  — в системе поля
       /aruco_pose/status  (std_msgs/String)             — JSON: сколько меток, качество

Параметры:
  markers_map_file   (str)   — путь к markers.txt
  camera_frame       (str)   — TF-фрейм камеры, default: 'camera_link'
  world_frame        (str)   — TF-фрейм поля,   default: 'map'
  marker_size_m      (float) — размер метки по умолчанию, default: 0.18
  min_markers        (int)   — минимум меток для публикации, default: 1
  camera_info_topic  (str)   — для получения K и D, default: '/camera_1/camera_info'
"""

import json
import os
from typing import Dict, List, Optional, Tuple

import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from geometry_msgs.msg import PoseStamped, Quaternion
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String

# Сообщения из пакета aruco_det_loc (в вашем проекте)
try:
    from aruco_det_loc.msg import Marker, MarkerArray
except ImportError:
    # fallback: если запускается вне ROS-окружения для тестирования
    Marker = None
    MarkerArray = None


# ──────────────────────────────────────────────────────────────
# Утилиты геометрии
# ──────────────────────────────────────────────────────────────

def _rvec_tvec_to_pose(rvec: np.ndarray, tvec: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Преобразует rvec/tvec в position и quaternion (x,y,z,w)."""
    R, _ = cv2.Rodrigues(rvec)
    # Конвертация rotation matrix → quaternion
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = 0.5 / np.sqrt(tr + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    position = tvec.flatten()
    quaternion = np.array([x, y, z, w])
    return position, quaternion


def _marker_corners_3d(size_m: float) -> np.ndarray:
    """Углы маркера в локальной системе координат (центр = 0)."""
    h = size_m / 2.0
    return np.array([
        [-h,  h, 0.0],
        [ h,  h, 0.0],
        [ h, -h, 0.0],
        [-h, -h, 0.0],
    ], dtype=np.float64)


# ──────────────────────────────────────────────────────────────
# Загрузка карты меток
# ──────────────────────────────────────────────────────────────

def load_marker_map(path: str, default_size: float = 0.18) -> Dict[int, dict]:
    """
    Формат строки markers.txt (из aruco_map):
      <id>  <x>  <y>  <z>  [<size>]
    Возвращает dict: {marker_id: {'pos': np.array([x,y,z]), 'size': float}}
    """
    markers: Dict[int, dict] = {}
    if not os.path.exists(path):
        return markers

    with open(path, 'r') as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split()
            if len(parts) < 4:
                continue
            mid   = int(parts[0])
            x, y, z = float(parts[1]), float(parts[2]), float(parts[3])
            size  = float(parts[4]) if len(parts) >= 5 else default_size
            markers[mid] = {'pos': np.array([x, y, z], dtype=np.float64), 'size': size}
    return markers


# ──────────────────────────────────────────────────────────────
# Нода
# ──────────────────────────────────────────────────────────────

class ArucoCoordPublisher(Node):

    def __init__(self):
        super().__init__('aruco_coord_publisher')

        # ── параметры ────────────────────────────────────────────
        self.declare_parameter('markers_map_file',
                               os.path.expanduser('~/sverk_ws/src/sverk_drone/odometry/aruco/aruco_map/config/markers.txt'))
        self.declare_parameter('camera_frame',      'camera_link')
        self.declare_parameter('world_frame',       'map')
        self.declare_parameter('marker_size_m',     0.18)
        self.declare_parameter('min_markers',       1)
        self.declare_parameter('camera_info_topic', '/camera_1/camera_info')

        map_file    = self.get_parameter('markers_map_file').value
        self._cam_frame   = self.get_parameter('camera_frame').value
        self._world_frame = self.get_parameter('world_frame').value
        self._def_size    = self.get_parameter('marker_size_m').value
        self._min_markers = self.get_parameter('min_markers').value
        cam_info_topic    = self.get_parameter('camera_info_topic').value

        # ── карта меток ──────────────────────────────────────────
        self._marker_map = load_marker_map(map_file, self._def_size)
        self.get_logger().info(
            f'Загружено меток в карте: {len(self._marker_map)} из {map_file}'
        )

        # ── матрица камеры (будет заполнена из /camera_info) ─────
        self._K: Optional[np.ndarray] = None   # (3,3)
        self._D: Optional[np.ndarray] = None   # (4,) или (5,) дисторсия

        # ── подписки / публикации ────────────────────────────────
        qos_be = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=1,
        )

        self.create_subscription(CameraInfo, cam_info_topic, self._on_camera_info, qos_be)

        if MarkerArray is not None:
            self.create_subscription(
                MarkerArray, '/aruco/markers', self._on_markers, 10
            )
        else:
            self.get_logger().warn(
                'aruco_det_loc.msg не найден — подписка на /aruco/markers отключена. '
                'Убедитесь, что пакет aruco_det_loc собран.'
            )

        self._pub_pose   = self.create_publisher(PoseStamped, '/aruco_pose/local', 10)
        self._pub_status = self.create_publisher(String, '/aruco_pose/status', 10)

        self.get_logger().info('aruco_coord_publisher запущен.')

    # ─────────────────────────────────────────────────────────────

    def _on_camera_info(self, msg: CameraInfo) -> None:
        """Получаем матрицу камеры K и коэффициенты дисторсии D."""
        if self._K is not None:
            return  # достаточно одного раза
        K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        D = np.array(msg.d, dtype=np.float64)
        self._K = K
        self._D = D
        self.get_logger().info(
            f'CameraInfo получен: fx={K[0,0]:.1f} fy={K[1,1]:.1f}'
        )

    def _on_markers(self, msg) -> None:  # msg: MarkerArray
        """
        Получаем список обнаруженных ArUco-меток.
        Каждый Marker содержит:
          - marker_id    (int)
          - corners      (float64[8]) — [x0,y0, x1,y1, x2,y2, x3,y3] пиксели
        """
        if self._K is None:
            self.get_logger().warn('CameraInfo ещё не получен, пропуск кадра.')
            return

        known: List[dict] = []  # метки с известными мировыми координатами

        for marker in msg.markers:
            mid = marker.marker_id
            if mid not in self._marker_map:
                continue  # метка не в карте

            info = self._marker_map[mid]
            world_pos  = info['pos']    # центр метки в системе поля
            marker_size = info['size']

            # Пиксельные координаты углов (8 float → (4,2))
            corners_px = np.array(marker.corners, dtype=np.float64).reshape(4, 2)

            # 3D-координаты углов метки в системе поля
            local_corners = _marker_corners_3d(marker_size)
            world_corners = local_corners + world_pos  # сдвиг на позицию метки

            known.append({
                'mid':           mid,
                'corners_px':    corners_px,
                'world_corners': world_corners,
                'world_pos':     world_pos,
            })

        if len(known) < self._min_markers:
            status = json.dumps({
                'visible_known': len(known),
                'min_required':  self._min_markers,
                'pose_published': False,
            })
            self._pub_status.publish(String(data=status))
            return

        # ── PnP по всем видимым меткам совместно ────────────────
        all_world_pts = np.vstack([m['world_corners'] for m in known])
        all_img_pts   = np.vstack([m['corners_px']    for m in known])

        try:
            success, rvec, tvec = cv2.solvePnP(
                all_world_pts,
                all_img_pts,
                self._K,
                self._D,
                flags=cv2.SOLVEPNP_ITERATIVE,
            )
        except cv2.error as e:
            self.get_logger().warn(f'solvePnP ошибка: {e}')
            return

        if not success:
            return

        # tvec — позиция камеры в системе поля
        position, quaternion = _rvec_tvec_to_pose(rvec, tvec)

        # ── публикация PoseStamped ───────────────────────────────
        pose_msg = PoseStamped()
        pose_msg.header.stamp    = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = self._world_frame

        pose_msg.pose.position.x = float(position[0])
        pose_msg.pose.position.y = float(position[1])
        pose_msg.pose.position.z = float(position[2])

        pose_msg.pose.orientation.x = float(quaternion[0])
        pose_msg.pose.orientation.y = float(quaternion[1])
        pose_msg.pose.orientation.z = float(quaternion[2])
        pose_msg.pose.orientation.w = float(quaternion[3])

        self._pub_pose.publish(pose_msg)

        # ── статус ───────────────────────────────────────────────
        ids_seen = [m['mid'] for m in known]
        status = json.dumps({
            'visible_known':  len(known),
            'marker_ids':     ids_seen,
            'position_m':     [round(float(v), 4) for v in position],
            'pose_published': True,
        })
        self._pub_status.publish(String(data=status))

        self.get_logger().debug(
            f'ArUco pose: pos={position.round(3)}, markers={ids_seen}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = ArucoCoordPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
