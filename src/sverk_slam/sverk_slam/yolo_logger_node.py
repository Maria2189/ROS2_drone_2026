"""
sverk_slam/yolo_logger_node.py

Логгирование YOLO-детекций: timestamp + кроп объекта сохраняется на диск.

Структура директории логов:
  <log_dir>/
    detections.jsonl        — строки NDJSON: {timestamp, class, conf, cx, cy, w, h, image_file}
    images/
      <timestamp>_<class>_<conf>.jpg  — кроп bbox объекта (или полный кадр)

Подписки:
  /yolo/detections   (std_msgs/String)   — JSON-список детекций из yolo_node
  <image_topic>      (sensor_msgs/Image) — оригинальный кадр

Параметры:
  log_dir        (str)   — куда сохранять, default: ~/yolo_logs
  image_topic    (str)   — default: /camera_1/image_raw
  save_full_frame (bool) — если true, сохраняет весь кадр, иначе только кроп
  min_conf       (float) — минимальная уверенность для записи, default: 0.0 (все)
  classes_filter (str)   — через запятую, пусто = все классы. Пример: "cheb_orange,cheburashka"
  crop_padding   (int)   — отступ вокруг bbox в пикселях, default: 10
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

# Ширина и высота bbox в нормализованных координатах
# хранится в детекции как w, h относительно размера кадра


class YoloLoggerNode(Node):
    """
    Слушает /yolo/detections и /camera_1/image_raw,
    при каждой детекции сохраняет:
      - запись в detections.jsonl
      - JPEG-файл кропа (или полного кадра)
    """

    def __init__(self):
        super().__init__('yolo_logger_node')

        # ── параметры ────────────────────────────────────────────
        self.declare_parameter('log_dir',         os.path.expanduser('~/yolo_logs'))
        self.declare_parameter('image_topic',     '/camera_1/image_raw')
        self.declare_parameter('save_full_frame', False)
        self.declare_parameter('min_conf',        0.0)
        self.declare_parameter('classes_filter',  '')
        self.declare_parameter('crop_padding',    10)

        self._log_dir         = self.get_parameter('log_dir').value
        self._image_topic     = self.get_parameter('image_topic').value
        self._save_full_frame = self.get_parameter('save_full_frame').value
        self._min_conf        = self.get_parameter('min_conf').value
        self._crop_padding    = self.get_parameter('crop_padding').value

        classes_str = self.get_parameter('classes_filter').value
        self._classes_filter = (
            {c.strip() for c in classes_str.split(',') if c.strip()}
            if classes_str else None          # None = все классы
        )

        # ── подготовка директорий ───────────────────────────────
        self._img_dir = os.path.join(self._log_dir, 'images')
        os.makedirs(self._img_dir, exist_ok=True)

        self._jsonl_path = os.path.join(self._log_dir, 'detections.jsonl')
        self._jsonl_file = open(self._jsonl_path, 'a', encoding='utf-8')

        self.get_logger().info(f'Логи → {self._log_dir}')

        # ── синхронизация кадра ─────────────────────────────────
        self._bridge   = CvBridge()
        self._last_frame: Optional[np.ndarray] = None
        self._last_frame_stamp: Optional[float] = None  # секунды ROS

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=1,
        )
        self.create_subscription(Image, self._image_topic, self._on_image, qos)
        self.create_subscription(String, '/yolo/detections', self._on_detections, 10)

        # ── статистика ──────────────────────────────────────────
        self._saved_total = 0
        self.create_timer(30.0, self._log_stats)

        self.get_logger().info(
            f'yolo_logger готов. topic={self._image_topic}, '
            f'min_conf={self._min_conf}, '
            f'filter={self._classes_filter or "все классы"}'
        )

    # ─────────────────────────────────────────────────────────────

    def _on_image(self, msg: Image) -> None:
        """Кэшируем последний кадр."""
        try:
            self._last_frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self._last_frame_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        except Exception as e:
            self.get_logger().warn(f'cv_bridge: {e}')

    def _on_detections(self, msg: String) -> None:
        """Обрабатываем список детекций."""
        if self._last_frame is None:
            return

        try:
            detections = json.loads(msg.data)
        except json.JSONDecodeError as e:
            self.get_logger().warn(f'JSON parse: {e}')
            return

        if not detections:
            return

        frame     = self._last_frame.copy()
        ros_stamp = self._last_frame_stamp
        h, w      = frame.shape[:2]

        # Системное время + ROS-время (для отображения)
        wall_ts   = time.time()
        dt_str    = datetime.fromtimestamp(wall_ts).strftime('%Y%m%d_%H%M%S_%f')

        for det in detections:
            cls  = det.get('class', 'unknown')
            conf = float(det.get('conf', 0.0))

            # ── фильтры ─────────────────────────────────────────
            if conf < self._min_conf:
                continue
            if self._classes_filter and cls not in self._classes_filter:
                continue

            # ── вычисляем bbox в пикселях ────────────────────────
            cx_n = float(det.get('cx', 0.5))
            cy_n = float(det.get('cy', 0.5))
            bw_n = float(det.get('w',  0.5))
            bh_n = float(det.get('h',  0.5))

            x1 = int((cx_n - bw_n / 2) * w)
            y1 = int((cy_n - bh_n / 2) * h)
            x2 = int((cx_n + bw_n / 2) * w)
            y2 = int((cy_n + bh_n / 2) * h)

            # ── сохраняем изображение ────────────────────────────
            img_filename = f'{dt_str}_{cls}_{conf:.2f}.jpg'
            img_path     = os.path.join(self._img_dir, img_filename)

            if self._save_full_frame:
                # Полный кадр с нарисованным bbox
                to_save = frame.copy()
                cv2.rectangle(to_save, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.putText(to_save, f'{cls} {conf:.2f}',
                            (x1, max(y1 - 5, 10)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2, cv2.LINE_AA)
            else:
                # Кроп с отступом
                pad = self._crop_padding
                cx1 = max(0, x1 - pad)
                cy1 = max(0, y1 - pad)
                cx2 = min(w, x2 + pad)
                cy2 = min(h, y2 + pad)
                to_save = frame[cy1:cy2, cx1:cx2]

            if to_save.size == 0:
                continue

            cv2.imwrite(img_path, to_save, [cv2.IMWRITE_JPEG_QUALITY, 90])

            # ── запись в JSONL ───────────────────────────────────
            record = {
                'timestamp_wall': wall_ts,
                'timestamp_iso':  datetime.fromtimestamp(wall_ts).isoformat(),
                'timestamp_ros':  ros_stamp,
                'class':          cls,
                'conf':           round(conf, 3),
                'cx':             round(cx_n, 4),
                'cy':             round(cy_n, 4),
                'w':              round(bw_n, 4),
                'h':              round(bh_n, 4),
                'bbox_px':        [x1, y1, x2, y2],
                'image_file':     img_filename,
            }
            self._jsonl_file.write(json.dumps(record, ensure_ascii=False) + '\n')
            self._jsonl_file.flush()

            self._saved_total += 1
            self.get_logger().debug(
                f'Сохранено: {img_filename}  ({cls} {conf:.2f})'
            )

    def _log_stats(self):
        self.get_logger().info(
            f'yolo_logger: сохранено записей={self._saved_total}, '
            f'лог={self._jsonl_path}'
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
