"""
sverk_slam/yolo_logger_node.py

Логгирование YOLO-детекций: сохраняет полное изображение из /yolo/image_debug
(с уже нарисованными боксами) + запись в JSONL.

Структура директории логов:
  <log_dir>/
    detections.jsonl   — NDJSON, одна строка на кадр с детекциями:
                         {timestamp, classes, image_file, detections:[...]}
    images/
      <timestamp>_<classes>.jpg  — полный debug-кадр со всеми боксами

Подписки:
  /yolo/detections   (std_msgs/String)   — JSON-список детекций из yolo_node
  /yolo/image_debug  (sensor_msgs/Image) — кадр с нарисованными боксами

Параметры:
  log_dir        (str)   — куда сохранять, default: ~/yolo_logs
  min_conf       (float) — минимальная уверенность для записи, default: 0.0
  classes_filter (str)   — через запятую, пусто = все. Пример: "cheb_orange,cheburashka"
"""

import json
import os
import time
from datetime import datetime
from typing import Optional

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge


class YoloLoggerNode(Node):

    def __init__(self):
        super().__init__('yolo_logger_node')

        # ── параметры ────────────────────────────────────────────
        self.declare_parameter('log_dir',        os.path.expanduser('~/yolo_logs'))
        self.declare_parameter('min_conf',       0.0)
        self.declare_parameter('classes_filter', '')

        self._log_dir  = self.get_parameter('log_dir').value
        self._min_conf = self.get_parameter('min_conf').value

        classes_str = self.get_parameter('classes_filter').value
        self._classes_filter = (
            {c.strip() for c in classes_str.split(',') if c.strip()}
            if classes_str else None   # None = все классы
        )

        # ── директории ──────────────────────────────────────────
        self._img_dir = os.path.join(self._log_dir, 'images')
        os.makedirs(self._img_dir, exist_ok=True)

        self._jsonl_path = os.path.join(self._log_dir, 'detections.jsonl')
        self._jsonl_file = open(self._jsonl_path, 'a', encoding='utf-8')

        self.get_logger().info(f'Логи → {self._log_dir}')

        # ── кэш последнего debug-кадра ──────────────────────────
        self._bridge = CvBridge()
        self._last_debug_frame: Optional[np.ndarray] = None
        self._last_debug_stamp: Optional[float] = None

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=1,
        )

        # Подписка на debug-изображение (уже с боксами)
        self.create_subscription(Image, '/yolo/image_debug', self._on_debug_image, qos)
        # Подписка на детекции
        self.create_subscription(String, '/yolo/detections', self._on_detections, 10)

        self._saved_total = 0
        self.create_timer(30.0, self._log_stats)

        self.get_logger().info(
            f'yolo_logger готов. '
            f'min_conf={self._min_conf}, '
            f'filter={self._classes_filter or "все классы"}'
        )

    # ─────────────────────────────────────────────────────────────

    def _on_debug_image(self, msg: Image) -> None:
        """Кэшируем последний debug-кадр (с нарисованными боксами)."""
        try:
            self._last_debug_frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self._last_debug_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        except Exception as e:
            self.get_logger().warn(f'cv_bridge: {e}')

    def _on_detections(self, msg: String) -> None:
        """При каждом сообщении с детекциями сохраняем один кадр."""
        if self._last_debug_frame is None:
            return

        try:
            detections = json.loads(msg.data)
        except json.JSONDecodeError as e:
            self.get_logger().warn(f'JSON parse: {e}')
            return

        if not detections:
            return

        # Применяем фильтры — оставляем только нужные классы/conf
        filtered = [
            d for d in detections
            if float(d.get('conf', 0)) >= self._min_conf
            and (self._classes_filter is None or d.get('class') in self._classes_filter)
        ]

        if not filtered:
            return

        # Имя файла: timestamp + все классы на кадре
        wall_ts   = time.time()
        dt_str    = datetime.fromtimestamp(wall_ts).strftime('%Y%m%d_%H%M%S_%f')
        cls_str   = '+'.join(sorted({d['class'] for d in filtered}))
        img_filename = f'{dt_str}_{cls_str}.jpg'
        img_path     = os.path.join(self._img_dir, img_filename)

        # Сохраняем debug-кадр целиком (боксы уже нарисованы yolo_node)
        cv2.imwrite(img_path, self._last_debug_frame, [cv2.IMWRITE_JPEG_QUALITY, 92])

        # Одна запись в JSONL на весь кадр
        record = {
            'timestamp_wall': wall_ts,
            'timestamp_iso':  datetime.fromtimestamp(wall_ts).isoformat(),
            'timestamp_ros':  self._last_debug_stamp,
            'classes':        cls_str,
            'image_file':     img_filename,
            'detections':     filtered,
        }
        self._jsonl_file.write(json.dumps(record, ensure_ascii=False) + '\n')
        self._jsonl_file.flush()

        self._saved_total += 1
        self.get_logger().info(
            f'Сохранено: {img_filename}  [{cls_str}]'
        )

    def _log_stats(self):
        self.get_logger().info(
            f'yolo_logger: кадров сохранено={self._saved_total}'
        )

    def destroy_node(self):
        self._jsonl_file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = YoloLoggerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()