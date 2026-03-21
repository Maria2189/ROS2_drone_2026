"""
sverk_slam/yolo_ros_node.py

Детектирование объектов YOLOv8n на стандартных COCO-весах.

Маппинг COCO → воркшоп:
  COCO class 49  "orange"     → 'orange'      (апельсин)
  COCO class 77  "teddy bear" → 'cheburashka' (Чебурашка)

  cheb_orange (Чебурашка с апельсином = ФИНИШ) определяется динамически:
    если боксы teddy_bear и orange перекрываются (IoU ≥ порога),
    teddy_bear переименовывается в 'cheb_orange', а orange — в 'orange_in_cheb'.

Подписки:
  <image_topic>  (sensor_msgs/Image, по умолчанию /camera_1/image_raw)

Публикации:
  /yolo/detections   (std_msgs/String)   — JSON список детекций
  /yolo/image_debug  (sensor_msgs/Image) — кадр с нарисованными боксами
"""

import json
import time
from pathlib import Path
from typing import List, Dict, Any

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge


# ──────────────────────────────────────────────────────────────
# Маппинг COCO ID → наш класс
# ──────────────────────────────────────────────────────────────
COCO_TO_CLASS: Dict[int, str] = {
    49: 'orange',
    77: 'cheburashka',
}

# Только эти классы пропускаем через NMS (остальные игнорируем)
ACTIVE_COCO_IDS = set(COCO_TO_CLASS.keys())

# Цвета рамок (BGR)
BOX_COLORS: Dict[str, tuple] = {
    'orange':        (0,  165, 255),   # оранжевый
    'cheburashka':   (0,  200,  80),   # зелёный
    'cheb_orange':   (0,   40, 220),   # красный  ← финиш!
    'orange_in_cheb':(50, 100, 200),   # приглушённый
}
DEFAULT_COLOR = (180, 180, 180)

# Модель по умолчанию (скачается автоматически если нет)
DEFAULT_MODEL = 'yolov8n.pt'


# ──────────────────────────────────────────────────────────────
# Утилиты
# ──────────────────────────────────────────────────────────────

def _iou(a: List[float], b: List[float]) -> float:
    """IoU двух боксов [x1,y1,x2,y2]."""
    ix1 = max(a[0], b[0])
    iy1 = max(a[1], b[1])
    ix2 = min(a[2], b[2])
    iy2 = min(a[3], b[3])
    inter = max(0, ix2 - ix1) * max(0, iy2 - iy1)
    if inter == 0:
        return 0.0
    area_a = (a[2]-a[0]) * (a[3]-a[1])
    area_b = (b[2]-b[0]) * (b[3]-b[1])
    return inter / (area_a + area_b - inter)


def _orange_inside_bear(bear: List[float], orange: List[float]) -> float:
    """
    Доля площади orange-бокса, которая находится внутри bear-бокса.
    Используется как дополнительный критерий (orange маленький, внутри большого).
    """
    ix1 = max(bear[0], orange[0])
    iy1 = max(bear[1], orange[1])
    ix2 = min(bear[2], orange[2])
    iy2 = min(bear[3], orange[3])
    inter = max(0, ix2 - ix1) * max(0, iy2 - iy1)
    area_orange = max(1, (orange[2]-orange[0]) * (orange[3]-orange[1]))
    return inter / area_orange


def _classify_detections(
    raw: List[Dict],
    cheb_orange_iou: float = 0.10,
) -> List[Dict]:
    """
    Принимает список сырых детекций (class='orange'|'cheburashka').
    Возвращает список с переклассифицированными cheb_orange.

    Логика:
      Для каждого teddy_bear ищем ближайший orange.
      Если IoU ≥ cheb_orange_iou ИЛИ orange ≥50% внутри bear-бокса
      → teddy_bear становится cheb_orange.
    """
    bears   = [d for d in raw if d['class'] == 'cheburashka']
    oranges = [d for d in raw if d['class'] == 'orange']
    other   = [d for d in raw if d['class'] not in ('cheburashka', 'orange')]

    matched_orange_idx = set()

    result = list(other)
    for bear in bears:
        bear_box = bear['_xyxy']
        best_score = 0.0
        best_oi    = -1

        for oi, orange in enumerate(oranges):
            if oi in matched_orange_idx:
                continue
            orange_box = orange['_xyxy']
            iou   = _iou(bear_box, orange_box)
            inside = _orange_inside_bear(bear_box, orange_box)
            score  = max(iou, inside)
            if score > best_score:
                best_score = score
                best_oi    = oi

        if best_score >= cheb_orange_iou and best_oi >= 0:
            # Это cheb_orange!
            new_bear = dict(bear)
            new_bear['class'] = 'cheb_orange'
            result.append(new_bear)

            new_orange = dict(oranges[best_oi])
            new_orange['class'] = 'orange_in_cheb'
            result.append(new_orange)
            matched_orange_idx.add(best_oi)
        else:
            # Orange не найден в первом проходе — помечаем bear для второго прохода
            bear['_needs_crop_check'] = True
            result.append(bear)

    # Оставшиеся oranges без пары
    for oi, orange in enumerate(oranges):
        if oi not in matched_orange_idx:
            result.append(orange)

    return result


def _crop_check_bears(
    result: List[Dict],
    frame: np.ndarray,
    model,
    crop_conf: float = 0.15,
) -> List[Dict]:
    """
    Второй проход: для bear-детекций без апельсина кропаем bbox
    и запускаем инференс заново с низким порогом conf только для orange (49).
    Если апельсин найден внутри кропа — переименовываем в cheb_orange.
    """
    h, w = frame.shape[:2]
    out = []
    for d in result:
        if not d.pop('_needs_crop_check', False):
            out.append(d)
            continue

        x1, y1, x2, y2 = (int(v) for v in d['_xyxy'])
        # Небольшой отступ чтобы не срезать края
        pad = 10
        cx1 = max(0, x1 - pad)
        cy1 = max(0, y1 - pad)
        cx2 = min(w, x2 + pad)
        cy2 = min(h, y2 + pad)
        crop = frame[cy1:cy2, cx1:cx2]

        if crop.size == 0:
            out.append(d)
            continue

        try:
            crop_results = model(
                crop,
                conf=crop_conf,
                classes=[49],   # только orange
                verbose=False,
            )[0]
        except Exception:
            out.append(d)
            continue

        if len(crop_results.boxes) > 0:
            # Апельсин найден внутри кропа — это cheb_orange
            new_bear = dict(d)
            new_bear['class'] = 'cheb_orange'
            out.append(new_bear)
        else:
            out.append(d)

    return out


# ──────────────────────────────────────────────────────────────
# ROS 2 нода
# ──────────────────────────────────────────────────────────────

class YoloNode(Node):

    def __init__(self):
        super().__init__('yolo_node')

        # ── параметры ──────────────────────────────────────────
        self.declare_parameter('model_path',      DEFAULT_MODEL)
        self.declare_parameter('conf_thresh',     0.45)
        self.declare_parameter('iou_nms',         0.45)
        self.declare_parameter('max_fps',         5.0)
        self.declare_parameter('cheb_orange_iou', 0.10)
        self.declare_parameter('image_topic',     '/camera_1/image_raw')
        self.declare_parameter('device',          'cpu')

        model_path      = self.get_parameter('model_path').value
        self._conf      = self.get_parameter('conf_thresh').value
        self._iou_nms   = self.get_parameter('iou_nms').value
        self._max_fps   = self.get_parameter('max_fps').value
        self._cheb_iou  = self.get_parameter('cheb_orange_iou').value
        image_topic     = self.get_parameter('image_topic').value
        device          = self.get_parameter('device').value

        # ── модель ─────────────────────────────────────────────
        self.get_logger().info(f'Загрузка YOLOv8: {model_path}')
        try:
            from ultralytics import YOLO
            # Если файл не найден — ultralytics скачает yolov8n.pt автоматически
            self._model = YOLO(model_path)
            self._model.to(device)
            self.get_logger().info('Модель загружена.')
        except Exception as e:
            self.get_logger().error(f'Ошибка загрузки модели: {e}')
            raise

        self._bridge = CvBridge()
        self._last_t = 0.0

        # ── подписки ───────────────────────────────────────────
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=1,
        )
        self.create_subscription(Image, image_topic, self._on_image, sensor_qos)

        # ── публикации ─────────────────────────────────────────
        self._pub_det   = self.create_publisher(String, '/yolo/detections',  10)
        self._pub_debug = self.create_publisher(Image,  '/yolo/image_debug', 10)

        # ── статистика ─────────────────────────────────────────
        self._frames = 0
        self._total_dets = 0
        self.create_timer(15.0, self._log_stats)

        self.get_logger().info(
            f'YOLO нода готова. Топик: {image_topic}, '
            f'conf={self._conf}, cheb_iou={self._cheb_iou}'
        )

    # ──────────────────────────────────────────────────────────
    # Callback
    # ──────────────────────────────────────────────────────────

    def _on_image(self, msg: Image) -> None:
        now = time.monotonic()
        if now - self._last_t < 1.0 / self._max_fps:
            return
        self._last_t = now
        self._frames += 1

        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f'cv_bridge: {e}')
            return

        h, w = frame.shape[:2]

        # ── инференс (только нужные классы) ───────────────────
        results = self._model(
            frame,
            conf=self._conf,
            iou=self._iou_nms,
            classes=list(ACTIVE_COCO_IDS),
            verbose=False,
        )[0]

        # ── собираем сырые детекции ────────────────────────────
        raw: List[Dict] = []
        for box in results.boxes:
            coco_id  = int(box.cls[0])
            conf     = float(box.conf[0])
            xyxy     = box.xyxy[0].tolist()
            cls_name = COCO_TO_CLASS.get(coco_id)
            if cls_name is None:
                continue

            x1, y1, x2, y2 = xyxy
            raw.append({
                'class': cls_name,
                'conf':  round(conf, 3),
                'cx':    round(((x1+x2)/2) / w, 4),
                'cy':    round(((y1+y2)/2) / h, 4),
                'w':     round((x2-x1) / w, 4),
                'h':     round((y2-y1) / h, 4),
                '_xyxy': xyxy,   # временное поле, удалим ниже
            })

        # ── переклассификация cheb_orange (1й проход: IoU/inside) ──
        detections = _classify_detections(raw, self._cheb_iou)

        # ── 2й проход: кроп bear-боксов без найденного апельсина ──
        detections = _crop_check_bears(detections, frame, self._model)

        # ── публикация JSON (без _xyxy) ────────────────────────
        pub_list = [{k: v for k, v in d.items() if k != '_xyxy'}
                    for d in detections]
        self._pub_det.publish(String(data=json.dumps(pub_list)))
        self._total_dets += len(pub_list)

        # ── debug-изображение ──────────────────────────────────
        debug = frame.copy()
        for d in detections:
            xyxy = d.get('_xyxy')
            if xyxy is None:
                continue
            x1, y1, x2, y2 = (int(v) for v in xyxy)
            cls  = d['class']
            conf = d['conf']
            color = BOX_COLORS.get(cls, DEFAULT_COLOR)

            thickness = 3 if cls == 'cheb_orange' else 2
            cv2.rectangle(debug, (x1, y1), (x2, y2), color, thickness)

            label = f'{cls} {conf:.2f}'
            (lw, lh), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
            cv2.rectangle(debug, (x1, y1-lh-6), (x1+lw+4, y1), color, -1)
            cv2.putText(debug, label, (x1+2, y1-4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255,255,255), 1, cv2.LINE_AA)

            # Финиш — дополнительная рамка
            if cls == 'cheb_orange':
                cv2.rectangle(debug, (x1-3, y1-3), (x2+3, y2+3), (0, 0, 255), 1)

        try:
            dbg_msg = self._bridge.cv2_to_imgmsg(debug, encoding='bgr8')
            dbg_msg.header = msg.header
            self._pub_debug.publish(dbg_msg)
        except Exception:
            pass

    def _log_stats(self):
        self.get_logger().info(
            f'Кадров обработано: {self._frames}, '
            f'детекций всего: {self._total_dets}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = YoloNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()