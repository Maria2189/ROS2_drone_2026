"""
sverk_slam/yolo_ros_node.py

Детектирование объектов YOLOv8n — поддержка CPU и Hailo 8L.

Маппинг COCO → воркшоп:
  COCO class 49  "orange"     → 'orange'      (апельсин)
  COCO class 77  "teddy bear" → 'cheburashka' (Чебурашка)

  cheb_orange (Чебурашка с апельсином = ФИНИШ) определяется динамически:
    если боксы teddy_bear и orange перекрываются (IoU ≥ порога),
    ИЛИ апельсин найден внутри bbox чебурашки по HSV-маске,
    teddy_bear переименовывается в 'cheb_orange'.

Бэкенды:
  device='cpu'   → ultralytics YOLO (.pt файл)
  device='hailo' → HailoRT (.hef файл), ускоритель Hailo 8L M.2

  Получить HEF:
    wget https://hailo-model-zoo.s3.amazonaws.com/ModelZoo/Compiled/v2.14.0/hailo8l/yolov8n.hef
    cp yolov8n.hef ~/sverk_ws/src/sverk_slam/models/

Подписки:
  <image_topic>  (sensor_msgs/Image, по умолчанию /camera_1/image_raw)

Публикации:
  /yolo/detections   (std_msgs/String)   — JSON список детекций
  /yolo/image_debug  (sensor_msgs/Image) — кадр с нарисованными боксами
"""

import json
import time
from typing import List, Dict

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge


# ──────────────────────────────────────────────────────────────
# Константы
# ──────────────────────────────────────────────────────────────

COCO_TO_CLASS: Dict[int, str] = {
    49: 'orange',
    77: 'cheburashka',
}
ACTIVE_COCO_IDS = set(COCO_TO_CLASS.keys())

BOX_COLORS: Dict[str, tuple] = {
    'orange':         (0,  165, 255),
    'cheburashka':    (0,  200,  80),
    'cheb_orange':    (0,   40, 220),  # ← финиш!
    'orange_in_cheb': (50, 100, 200),
}
DEFAULT_COLOR = (180, 180, 180)

DEFAULT_MODEL_CPU   = 'yolov8n.pt'
DEFAULT_MODEL_HAILO = 'yolov8n.hef'

# HSV-диапазон оранжевого для crop-проверки
ORANGE_HSV_LO = np.array([5,  120, 100], dtype=np.uint8)
ORANGE_HSV_HI = np.array([25, 255, 255], dtype=np.uint8)
ORANGE_MIN_AREA_FRAC = 0.03   # апельсин занимает ≥3% площади кропа


# ──────────────────────────────────────────────────────────────
# Утилиты геометрии
# ──────────────────────────────────────────────────────────────

def _iou(a: List[float], b: List[float]) -> float:
    """IoU двух боксов [x1,y1,x2,y2]."""
    ix1 = max(a[0], b[0]);  iy1 = max(a[1], b[1])
    ix2 = min(a[2], b[2]);  iy2 = min(a[3], b[3])
    inter = max(0, ix2 - ix1) * max(0, iy2 - iy1)
    if inter == 0:
        return 0.0
    return inter / ((a[2]-a[0])*(a[3]-a[1]) + (b[2]-b[0])*(b[3]-b[1]) - inter)


def _orange_inside_bear(bear: List[float], orange: List[float]) -> float:
    """Доля bbox апельсина, попавшая внутрь bbox чебурашки."""
    ix1 = max(bear[0], orange[0]);  iy1 = max(bear[1], orange[1])
    ix2 = min(bear[2], orange[2]);  iy2 = min(bear[3], orange[3])
    inter = max(0, ix2 - ix1) * max(0, iy2 - iy1)
    area  = max(1, (orange[2]-orange[0]) * (orange[3]-orange[1]))
    return inter / area


def _has_orange_hsv(crop: np.ndarray) -> bool:
    """True если в кропе достаточно оранжевых пикселей по HSV."""
    hsv  = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, ORANGE_HSV_LO, ORANGE_HSV_HI)
    frac = np.count_nonzero(mask) / max(1, mask.size)
    return frac >= ORANGE_MIN_AREA_FRAC


# ──────────────────────────────────────────────────────────────
# Классификация cheb_orange
# ──────────────────────────────────────────────────────────────

def _classify_detections(raw: List[Dict], cheb_orange_iou: float = 0.10) -> List[Dict]:
    """
    1й проход: ищем апельсин рядом с чебурашкой по IoU / inside-метрике.
    Bears без пары помечаются _needs_crop_check=True для 2го прохода.
    """
    bears   = [d for d in raw if d['class'] == 'cheburashka']
    oranges = [d for d in raw if d['class'] == 'orange']
    result  = [d for d in raw if d['class'] not in ('cheburashka', 'orange')]

    matched = set()
    for bear in bears:
        best_score, best_oi = 0.0, -1
        for oi, orange in enumerate(oranges):
            if oi in matched:
                continue
            score = max(_iou(bear['_xyxy'], orange['_xyxy']),
                        _orange_inside_bear(bear['_xyxy'], orange['_xyxy']))
            if score > best_score:
                best_score, best_oi = score, oi

        if best_score >= cheb_orange_iou and best_oi >= 0:
            result.append({**bear, 'class': 'cheb_orange'})
            result.append({**oranges[best_oi], 'class': 'orange_in_cheb'})
            matched.add(best_oi)
        else:
            bear['_needs_crop_check'] = True
            result.append(bear)

    for oi, orange in enumerate(oranges):
        if oi not in matched:
            result.append(orange)

    return result


def _crop_check_bears(result: List[Dict], frame: np.ndarray) -> List[Dict]:
    """
    2й проход: для bears без пары — кропаем bbox и ищем апельсин по HSV.
    Работает для любого бэкенда (CPU/Hailo), не требует второго прогона модели.
    """
    h, w = frame.shape[:2]
    out = []
    for d in result:
        if not d.pop('_needs_crop_check', False):
            out.append(d)
            continue

        x1, y1, x2, y2 = (int(v) for v in d['_xyxy'])
        pad  = 10
        crop = frame[max(0, y1-pad):min(h, y2+pad),
                     max(0, x1-pad):min(w, x2+pad)]

        if crop.size > 0 and _has_orange_hsv(crop):
            out.append({**d, 'class': 'cheb_orange'})
        else:
            out.append(d)

    return out


# ──────────────────────────────────────────────────────────────
# Бэкенд: Ultralytics CPU / CUDA
# ──────────────────────────────────────────────────────────────

class UltralyticsBackend:
    """Инференс через ultralytics YOLO (.pt файл)."""

    def __init__(self, model_path: str, device: str = 'cpu'):
        from ultralytics import YOLO
        self._model = YOLO(model_path)
        self._model.to(device)

    def infer(self, frame: np.ndarray, conf: float, iou: float) -> List[Dict]:
        h, w = frame.shape[:2]
        results = self._model(
            frame,
            conf=conf,
            iou=iou,
            classes=list(ACTIVE_COCO_IDS),
            verbose=False,
        )[0]

        raw = []
        for box in results.boxes:
            coco_id  = int(box.cls[0])
            cls_name = COCO_TO_CLASS.get(coco_id)
            if cls_name is None:
                continue
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            raw.append({
                'class': cls_name,
                'conf':  round(float(box.conf[0]), 3),
                'cx':    round(((x1+x2)/2) / w, 4),
                'cy':    round(((y1+y2)/2) / h, 4),
                'w':     round((x2-x1) / w, 4),
                'h':     round((y2-y1) / h, 4),
                '_xyxy': [x1, y1, x2, y2],
            })
        return raw


# ──────────────────────────────────────────────────────────────
# Бэкенд: Hailo 8L
# ──────────────────────────────────────────────────────────────

class HailoBackend:
    """
    Инференс через HailoRT Python API (.hef файл).

    Получить HEF (YOLOv8n скомпилированный для Hailo 8L):
      wget https://hailo-model-zoo.s3.amazonaws.com/ModelZoo/Compiled/v2.14.0/hailo8l/yolov8n.hef
      cp yolov8n.hef ~/sverk_ws/src/sverk_slam/models/

    Выходной слой содержит 'nms_postprocess':
      shape: (1, 1, num_classes, max_det, 5)
      5 значений: [y_min, x_min, y_max, x_max, score] — нормализованные
    """

    INPUT_SIZE = (640, 640)  # стандарт Hailo Model Zoo YOLOv8n

    def __init__(self, hef_path: str, conf: float = 0.45):
        from hailo_platform import (
            HEF, VDevice, HailoStreamInterface,
            InferVStreams, ConfigureParams,
            InputVStreamParams, OutputVStreamParams,
            FormatType,
        )
        self._InferVStreams = InferVStreams

        self._hef    = HEF(hef_path)
        self._target = VDevice()

        cfg = ConfigureParams.create_from_hef(
            self._hef, interface=HailoStreamInterface.PCIe
        )
        self._ng        = self._target.configure(self._hef, cfg)[0]
        self._ng_params = self._ng.create_params()

        self._in_params  = InputVStreamParams.make(
            self._ng, quantized=False, format_type=FormatType.FLOAT32
        )
        self._out_params = OutputVStreamParams.make(
            self._ng, quantized=False, format_type=FormatType.FLOAT32
        )

        self._in_name = self._hef.get_input_vstream_infos()[0].name

        out_infos      = self._hef.get_output_vstream_infos()
        nms_layers     = [i for i in out_infos if 'nms' in i.name.lower()]
        self._out_name = nms_layers[0].name if nms_layers else out_infos[0].name

    def _preprocess(self, frame: np.ndarray) -> np.ndarray:
        rgb     = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        resized = cv2.resize(rgb, self.INPUT_SIZE)
        norm    = resized.astype(np.float32) / 255.0
        return np.expand_dims(norm, axis=0)          # (1, 640, 640, 3)

    def _parse_nms(
        self, output: np.ndarray, conf_thresh: float, orig_h: int, orig_w: int
    ) -> List[Dict]:
        raw  = []
        data = np.squeeze(output)                    # (num_classes, max_det, 5)
        if data.ndim == 2:
            data = data[np.newaxis]

        for coco_id, cls_name in COCO_TO_CLASS.items():
            if coco_id >= data.shape[0]:
                continue
            for det in data[coco_id]:
                score = float(det[4])
                if score < conf_thresh:
                    continue
                # Hailo: [y1, x1, y2, x2] нормализованные
                y1n, x1n, y2n, x2n = det[0], det[1], det[2], det[3]
                raw.append({
                    'class': cls_name,
                    'conf':  round(score, 3),
                    'cx':    round((x1n + x2n) / 2, 4),
                    'cy':    round((y1n + y2n) / 2, 4),
                    'w':     round(x2n - x1n, 4),
                    'h':     round(y2n - y1n, 4),
                    '_xyxy': [x1n*orig_w, y1n*orig_h, x2n*orig_w, y2n*orig_h],
                })
        return raw

    def infer(self, frame: np.ndarray, conf: float, iou: float) -> List[Dict]:
        h, w = frame.shape[:2]
        inp  = self._preprocess(frame)

        with self._InferVStreams(
            self._ng, self._in_params, self._out_params
        ) as pipeline:
            with self._ng.activate(self._ng_params):
                output = pipeline.infer({self._in_name: inp})

        return self._parse_nms(output[self._out_name], conf, h, w)

    def close(self):
        try:
            self._target.release()
        except Exception:
            pass


# ──────────────────────────────────────────────────────────────
# ROS 2 нода
# ──────────────────────────────────────────────────────────────

class YoloNode(Node):

    def __init__(self):
        super().__init__('yolo_node')

        self.declare_parameter('model_path',      '')
        self.declare_parameter('conf_thresh',     0.45)
        self.declare_parameter('iou_nms',         0.45)
        self.declare_parameter('max_fps',         15.0)
        self.declare_parameter('cheb_orange_iou', 0.10)
        self.declare_parameter('image_topic',     '/camera_1/image_raw')
        self.declare_parameter('device',          'cpu')

        model_path = self.get_parameter('model_path').value
        self._conf = self.get_parameter('conf_thresh').value
        self._iou  = self.get_parameter('iou_nms').value
        self._fps  = self.get_parameter('max_fps').value
        self._ciou = self.get_parameter('cheb_orange_iou').value
        topic      = self.get_parameter('image_topic').value
        device     = self.get_parameter('device').value

        if not model_path:
            model_path = DEFAULT_MODEL_HAILO if device == 'hailo' else DEFAULT_MODEL_CPU

        self.get_logger().info(f'Загрузка модели [{device}]: {model_path}')
        try:
            if device == 'hailo':
                self._backend = HailoBackend(model_path, conf=self._conf)
            else:
                self._backend = UltralyticsBackend(model_path, device=device)
            self.get_logger().info(f'Модель загружена ({device}).')
        except Exception as e:
            self.get_logger().error(f'Ошибка загрузки модели: {e}')
            raise

        self._bridge = CvBridge()
        self._last_t = 0.0

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=1,
        )
        self.create_subscription(Image, topic, self._on_image, qos)
        self._pub_det   = self.create_publisher(String, '/yolo/detections',  10)
        self._pub_debug = self.create_publisher(Image,  '/yolo/image_debug', 10)

        self._frames = 0
        self._total_dets = 0
        self.create_timer(15.0, self._log_stats)

        self.get_logger().info(
            f'YOLO нода готова. device={device}, topic={topic}, '
            f'conf={self._conf}, cheb_iou={self._ciou}'
        )

    def _on_image(self, msg: Image) -> None:
        now = time.monotonic()
        if now - self._last_t < 1.0 / self._fps:
            return
        self._last_t = now
        self._frames += 1

        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f'cv_bridge: {e}')
            return

        raw        = self._backend.infer(frame, self._conf, self._iou)
        detections = _classify_detections(raw, self._ciou)
        detections = _crop_check_bears(detections, frame)

        pub_list = [{k: v for k, v in d.items() if k != '_xyxy'}
                    for d in detections]
        self._pub_det.publish(String(data=json.dumps(pub_list)))
        self._total_dets += len(pub_list)

        # debug-изображение
        debug = frame.copy()
        for d in detections:
            xyxy = d.get('_xyxy')
            if xyxy is None:
                continue
            x1, y1, x2, y2 = (int(v) for v in xyxy)
            cls   = d['class']
            color = BOX_COLORS.get(cls, DEFAULT_COLOR)
            thick = 3 if cls == 'cheb_orange' else 2
            cv2.rectangle(debug, (x1, y1), (x2, y2), color, thick)
            label = f'{cls} {d["conf"]:.2f}'
            (lw, lh), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
            cv2.rectangle(debug, (x1, y1-lh-6), (x1+lw+4, y1), color, -1)
            cv2.putText(debug, label, (x1+2, y1-4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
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
            f'Кадров: {self._frames}, детекций: {self._total_dets}'
        )

    def destroy_node(self):
        if hasattr(self._backend, 'close'):
            self._backend.close()
        super().destroy_node()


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