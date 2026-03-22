"""
sverk_slam/fisheye_undistort_node.py

Нода для исправления эффекта рыбьего глаза (fisheye / широкоугольная камера).

Поддерживает ДВЕ модели дисторсии:
  1. Pinhole + Brown-Conrady (стандартная cv2.undistort) — для умеренной дисторсии
  2. Fisheye Kannala-Brandt (cv2.fisheye.undistortImage) — для сильного рыбьего глаза

Модель выбирается параметром `distortion_model`:
  "radtan"   → cv2.undistort          (D: k1, k2, p1, p2, k3)
  "fisheye"  → cv2.fisheye.undistort  (D: k1, k2, k3, k4)

Параметры (берутся из calibration YAML или camera_info):
  camera_info_topic     — если задан, K и D берутся автоматически
  distortion_model      — "radtan" | "fisheye"
  fx, fy, cx, cy        — если camera_info не используется
  k1, k2, p1, p2, k3   — коэффициенты для radtan
  k1, k2, k3, k4       — коэффициенты для fisheye
  alpha                 — параметр масштабирования (0.0=обрезать, 1.0=полное поле)
  image_topic_in        — входной топик, default: /camera_1/image_raw
  image_topic_out       — выходной топик, default: /camera_1/image_undistorted
  publish_camera_info   — публиковать исправленный CameraInfo, default: true

Пример запуска:
  ros2 run sverk_slam fisheye_undistort_node \
    --ros-args \
    -p distortion_model:=fisheye \
    -p camera_info_topic:=/camera_1/camera_info

  # Если нет camera_info (параметры вручную):
  ros2 run sverk_slam fisheye_undistort_node \
    --ros-args \
    -p distortion_model:=fisheye \
    -p fx:=420.0 -p fy:=420.0 -p cx:=320.0 -p cy:=240.0 \
    -p k1:=-0.3 -p k2:=0.07 -p k3:=-0.008 -p k4:=0.0
"""

import numpy as np
import cv2
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge


class FisheyeUndistortNode(Node):

    def __init__(self):
        super().__init__('fisheye_undistort_node')

        # ── параметры ────────────────────────────────────────────
        self.declare_parameter('camera_info_topic',  '/camera_1/camera_info')
        self.declare_parameter('distortion_model',   'fisheye')   # radtan | fisheye
        self.declare_parameter('image_topic_in',     '/camera_1/image_raw')
        self.declare_parameter('image_topic_out',    '/camera_1/image_undistorted')
        self.declare_parameter('publish_camera_info', True)
        self.declare_parameter('alpha',               0.0)  # 0.0 = обрезать чёрные края

        # Ручные параметры (если нет camera_info)
        self.declare_parameter('fx', 0.0)
        self.declare_parameter('fy', 0.0)
        self.declare_parameter('cx', 0.0)
        self.declare_parameter('cy', 0.0)
        # radtan: k1,k2,p1,p2,k3
        self.declare_parameter('k1', 0.0)
        self.declare_parameter('k2', 0.0)
        self.declare_parameter('p1', 0.0)
        self.declare_parameter('p2', 0.0)
        self.declare_parameter('k3', 0.0)
        # fisheye дополнительный
        self.declare_parameter('k4', 0.0)

        self._model          = self.get_parameter('distortion_model').value
        self._alpha          = self.get_parameter('alpha').value
        self._topic_in       = self.get_parameter('image_topic_in').value
        self._topic_out      = self.get_parameter('image_topic_out').value
        self._pub_info       = self.get_parameter('publish_camera_info').value
        self._cam_info_topic = self.get_parameter('camera_info_topic').value

        self._bridge = CvBridge()

        # Матрицы (заполняются из camera_info или параметров)
        self._K: Optional[np.ndarray] = None
        self._D: Optional[np.ndarray] = None
        self._img_size: Optional[tuple] = None   # (width, height)

        # Карты исправления (precomputed once)
        self._map1: Optional[np.ndarray] = None
        self._map2: Optional[np.ndarray] = None
        self._K_new: Optional[np.ndarray] = None  # новая матрица после undistort

        # ── попытка загрузить параметры вручную ──────────────────
        self._try_load_manual_params()

        # ── подписки / публикации ────────────────────────────────
        qos_be = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=1,
        )

        if self._cam_info_topic:
            self.create_subscription(
                CameraInfo, self._cam_info_topic, self._on_camera_info, 10
            )

        self.create_subscription(Image, self._topic_in, self._on_image, qos_be)
        self._pub_image = self.create_publisher(Image, self._topic_out, 10)

        if self._pub_info:
            self._pub_cinfo = self.create_publisher(
                CameraInfo, self._topic_out.replace('image', 'camera_info'), 10
            )
        else:
            self._pub_cinfo = None

        self._last_cam_info: Optional[CameraInfo] = None
        self._frames_in  = 0
        self._frames_out = 0
        self.create_timer(30.0, self._log_stats)

        self.get_logger().info(
            f'fisheye_undistort: модель={self._model}, alpha={self._alpha}'
        )

    # ─────────────────────────────────────────────────────────────

    def _try_load_manual_params(self):
        """Загружает K и D из ручных параметров (если fx!=0)."""
        fx = self.get_parameter('fx').value
        fy = self.get_parameter('fy').value
        cx = self.get_parameter('cx').value
        cy = self.get_parameter('cy').value
        if fx == 0.0:
            return

        self._K = np.array([
            [fx,  0.0, cx],
            [0.0, fy,  cy],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)

        k1 = self.get_parameter('k1').value
        k2 = self.get_parameter('k2').value
        p1 = self.get_parameter('p1').value
        p2 = self.get_parameter('p2').value
        k3 = self.get_parameter('k3').value
        k4 = self.get_parameter('k4').value

        if self._model == 'fisheye':
            self._D = np.array([[k1], [k2], [k3], [k4]], dtype=np.float64)
        else:
            self._D = np.array([k1, k2, p1, p2, k3], dtype=np.float64)

        self.get_logger().info('Матрица камеры загружена из ручных параметров.')

    def _on_camera_info(self, msg: CameraInfo) -> None:
        """Получаем K и D из camera_info."""
        if self._K is not None:
            return  # уже загружено

        K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        D = np.array(msg.d, dtype=np.float64)

        # CameraInfo для fisheye хранит D как [k1,k2,k3,k4]
        if self._model == 'fisheye' and D.ndim == 1:
            # OpenCV fisheye ожидает (4,1)
            D = D[:4].reshape(4, 1)

        self._K = K
        self._D = D
        self._last_cam_info = msg
        self.get_logger().info(
            f'CameraInfo получен: {msg.width}x{msg.height}, '
            f'fx={K[0,0]:.1f} fy={K[1,1]:.1f}'
        )

    def _build_maps(self, h: int, w: int) -> None:
        """Вычисляем карты исправления один раз при первом кадре."""
        if self._map1 is not None:
            return
        if self._K is None or self._D is None:
            return

        self._img_size = (w, h)

        if self._model == 'fisheye':
            # Новая матрица без дисторсии (alpha: 0=обрезанное, 1=полное)
            self._K_new = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(
                self._K, self._D,
                (w, h), np.eye(3),
                balance=self._alpha,
            )
            self._map1, self._map2 = cv2.fisheye.initUndistortRectifyMap(
                self._K, self._D, np.eye(3), self._K_new,
                (w, h), cv2.CV_16SC2,
            )
        else:
            # radtan / Brown-Conrady
            self._K_new, roi = cv2.getOptimalNewCameraMatrix(
                self._K, self._D, (w, h), self._alpha
            )
            self._map1, self._map2 = cv2.initUndistortRectifyMap(
                self._K, self._D, None, self._K_new,
                (w, h), cv2.CV_16SC2,
            )

        self.get_logger().info(
            f'Карты исправления построены для {w}x{h}, модель={self._model}'
        )

    def _on_image(self, msg: Image) -> None:
        self._frames_in += 1

        if self._K is None or self._D is None:
            return

        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f'cv_bridge: {e}')
            return

        h, w = frame.shape[:2]
        self._build_maps(h, w)

        if self._map1 is None:
            return

        # Применяем карты исправления (быстрее чем undistort каждый раз)
        undistorted = cv2.remap(
            frame, self._map1, self._map2,
            interpolation=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT,
        )

        # Публикуем исправленное изображение
        try:
            out_msg = self._bridge.cv2_to_imgmsg(undistorted, encoding='bgr8')
            out_msg.header = msg.header
            self._pub_image.publish(out_msg)
            self._frames_out += 1
        except Exception as e:
            self.get_logger().warn(f'publish image: {e}')
            return

        # Публикуем исправленный CameraInfo (D=нули, K=K_new)
        if self._pub_cinfo and self._last_cam_info is not None and self._K_new is not None:
            info_out = CameraInfo()
            info_out.header    = msg.header
            info_out.width     = w
            info_out.height    = h
            info_out.k         = self._K_new.flatten().tolist()
            info_out.d         = [0.0, 0.0, 0.0, 0.0, 0.0]
            info_out.distortion_model = 'plumb_bob'
            # R = identity, P = K_new без нулевой колонки
            info_out.r = [1.0, 0.0, 0.0,
                          0.0, 1.0, 0.0,
                          0.0, 0.0, 1.0]
            P = np.zeros((3, 4))
            P[:3, :3] = self._K_new
            info_out.p = P.flatten().tolist()
            self._pub_cinfo.publish(info_out)

    def _log_stats(self):
        self.get_logger().info(
            f'fisheye_undistort: входных={self._frames_in}, '
            f'исправленных={self._frames_out}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = FisheyeUndistortNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
