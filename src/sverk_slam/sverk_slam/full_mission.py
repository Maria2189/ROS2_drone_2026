"""
sverk_slam/full_mission.py — финальная миссия: SLAM + exploration + YOLO.

Запуск через launch:
  ros2 launch sverk_slam full_mission.launch.py

Или напрямую:
  ros2 run sverk_slam mission
"""

import argparse
import json
import math
import threading
import time
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import rclpy
import rclpy.executors
import rclpy.node

from std_msgs.msg import Float32, String
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

import sverk_interfaces
from sverk_slam.slam_ros_node import SlamNode
from sverk_slam.yolo_ros_node import YoloNode


# ──────────────────────────────────────────────────────────────
# Журнал объектов
# ──────────────────────────────────────────────────────────────

@dataclass
class DetectedObject:
    cls:   str
    conf:  float
    wx:    float
    wy:    float
    stamp: float = field(default_factory=time.monotonic)


class ObjectLog:
    REPORT_CLASSES = {'orange', 'cheburashka', 'cheb_orange'}

    def __init__(self, dedup_dist: float = 0.60):
        self._objects: List[DetectedObject] = []
        self._lock = threading.Lock()
        self._dedup = dedup_dist

    def try_add(self, cls: str, conf: float, wx: float, wy: float) -> bool:
        if cls not in self.REPORT_CLASSES:
            return False
        with self._lock:
            for obj in self._objects:
                if obj.cls == cls:
                    if math.hypot(obj.wx - wx, obj.wy - wy) < self._dedup:
                        if conf > obj.conf:
                            obj.conf = conf
                        return False
            self._objects.append(DetectedObject(cls=cls, conf=conf, wx=wx, wy=wy))
            return True

    def all(self) -> List[DetectedObject]:
        with self._lock:
            return list(self._objects)

    def print_summary(self):
        objs = self.all()
        print('\n' + '=' * 60)
        print(f'  ИТОГ МИССИИ: обнаружено объектов: {len(objs)}')
        print('=' * 60)
        for o in sorted(objs, key=lambda x: x.cls):
            marker = '  *** ФИНИШ ***' if o.cls == 'cheb_orange' else ''
            print(
                f'  [{o.cls:<16}]  conf={o.conf:.2f}  '
                f'pos=({o.wx:+.2f}, {o.wy:+.2f}) м{marker}'
            )
        print('=' * 60 + '\n')


# ──────────────────────────────────────────────────────────────
# Слушатель детекций → журнал
# ──────────────────────────────────────────────────────────────

class DetectionListener:

    def __init__(
        self,
        node: rclpy.node.Node,
        obj_log: ObjectLog,
        slam_node: SlamNode,
        log_conf: float = 0.55,
        cam_hfov_deg: float = 62.0,
    ):
        self._log         = obj_log
        self._slam        = slam_node
        self._log_conf    = log_conf
        self._hfov        = cam_hfov_deg
        self._range_front = 1.0
        self._range_lock  = threading.Lock()

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=1,
        )
        node.create_subscription(
            Float32, 'sensor_1/range', self._on_range, sensor_qos
        )
        node.create_subscription(
            String, '/yolo/detections', self._on_detections, 10
        )

    def _on_range(self, msg: Float32):
        with self._range_lock:
            self._range_front = float(msg.data)

    def _on_detections(self, msg: String):
        pose = self._slam.get_pose()
        if pose is None:
            return
        dx, dy, dyaw = pose

        with self._range_lock:
            range_m = self._range_front

        try:
            dets = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        for d in dets:
            conf = d.get('conf', 0.0)
            cls  = d.get('class', '')
            if conf < self._log_conf:
                continue

            # Проекция bbox на мировые координаты через ToF + угол в кадре
            angle_offset = (d.get('cx', 0.5) - 0.5) * math.radians(self._hfov)
            obj_angle    = dyaw + angle_offset
            dist         = max(range_m, 0.15)
            ox = dx + math.cos(obj_angle) * dist
            oy = dy + math.sin(obj_angle) * dist

            added = self._log.try_add(cls, conf, ox, oy)
            if added:
                marker = '  *** ФИНИШ ***' if cls == 'cheb_orange' else ''
                print(
                    f'[YOLO] НОВЫЙ: {cls:<16}  conf={conf:.2f}  '
                    f'~({ox:+.2f}, {oy:+.2f}) м{marker}'
                )


# ──────────────────────────────────────────────────────────────
# Навигационные утилиты
# ──────────────────────────────────────────────────────────────

def scan_360(drone, slam_node: SlamNode, params: dict):
    pose = slam_node.get_pose()
    if pose is None:
        return
    x, y, _ = pose
    steps = params['scan_steps']
    for i in range(steps + 1):
        yaw = -math.pi + (2 * math.pi / steps) * i
        try:
            drone.controll.navigate_wait(
                x=x, y=y, z=params['fly_height_m'],
                yaw=yaw, speed=0.3, frame_id='map',
                tolerance=0.2, timeout=10.0,
            )
        except Exception:
            pass
        time.sleep(params['scan_pause_s'])


def choose_waypoint(slam_node: SlamNode, dx, dy, fx, fy, margin: float) -> Tuple[float, float]:
    if slam_node.is_path_clear(dx, dy, fx, fy):
        return fx, fy
    mid_x = dx + (fx - dx) * 0.6
    mid_y = dy + (fy - dy) * 0.6
    length = math.hypot(fx - dx, fy - dy) or 1.0
    perp_x = -(fy - dy) / length
    perp_y =  (fx - dx) / length
    for sign in (+1, -1):
        for offset in (margin, margin * 2):
            cx = mid_x + sign * perp_x * offset
            cy = mid_y + sign * perp_y * offset
            if slam_node.is_path_clear(dx, dy, cx, cy):
                return cx, cy
    return mid_x, mid_y


# ──────────────────────────────────────────────────────────────
# Главный цикл
# ──────────────────────────────────────────────────────────────

def run_mission(drone, slam_node: SlamNode, obj_log: ObjectLog, params: dict):
    start  = time.monotonic()
    limit  = params['max_explore_min'] * 60.0

    print('[Mission] Взлёт...')
    drone.controll.navigate_wait(
        x=0.0, y=0.0, z=params['fly_height_m'],
        yaw=0.0, speed=0.5, frame_id='body',
        auto_arm=True, tolerance=0.2, timeout=30.0,
    )
    time.sleep(2.0)

    print('[Mission] Начальное сканирование...')
    scan_360(drone, slam_node, params)

    iteration = 0
    while True:
        if time.monotonic() - start > limit:
            print(f'[Mission] Лимит времени ({params["max_explore_min"]} мин).')
            break

        pose = slam_node.get_pose()
        if pose is None:
            time.sleep(0.3)
            continue
        dx, dy, _ = pose

        frontier = slam_node.nearest_frontier()
        if frontier is None:
            print('[Mission] Frontiers не найдены — карта завершена.')
            break

        fx, fy = frontier
        dist = math.hypot(fx - dx, fy - dy)
        if dist < params['frontier_min_d_m']:
            time.sleep(0.2)
            continue

        wp_x, wp_y = choose_waypoint(
            slam_node, dx, dy, fx, fy, params['wall_margin_m']
        )
        target_yaw = math.atan2(fy - dy, fx - dx)

        iteration += 1
        print(
            f'[Mission] #{iteration} frontier ({fx:.2f},{fy:.2f}) '
            f'd={dist:.2f}м  wp ({wp_x:.2f},{wp_y:.2f})'
        )

        try:
            drone.controll.navigate_wait(
                x=wp_x, y=wp_y, z=params['fly_height_m'],
                yaw=target_yaw, speed=params['cruise_speed'],
                frame_id='map',
                tolerance=params['nav_tolerance_m'],
                timeout=params['nav_timeout_s'],
            )
        except (TimeoutError, RuntimeError) as e:
            print(f'[Mission] Навигация: {e}')
            continue

        time.sleep(0.5)
        scan_360(drone, slam_node, params)

    print('[Mission] Посадка...')
    drone.controll.land(timeout=15.0)


# ──────────────────────────────────────────────────────────────
# Точка входа
# ──────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)

    # Ноды
    slam_node = SlamNode()
    yolo_node = YoloNode()
    aux_node  = rclpy.node.Node('det_listener')

    # Параметры миссии из ROS params (или дефолты)
    def gp(node, name, default):
        node.declare_parameter(name, default)
        return node.get_parameter(name).value

    params = {
        'fly_height_m':     gp(aux_node, 'fly_height_m',     1.0),
        'cruise_speed':     gp(aux_node, 'cruise_speed',     0.4),
        'scan_steps':       gp(aux_node, 'scan_steps',       8),
        'scan_pause_s':     gp(aux_node, 'scan_pause_s',     0.8),
        'nav_tolerance_m':  gp(aux_node, 'nav_tolerance_m',  0.25),
        'nav_timeout_s':    gp(aux_node, 'nav_timeout_s',    30.0),
        'frontier_min_d_m': gp(aux_node, 'frontier_min_d_m', 0.30),
        'max_explore_min':  gp(aux_node, 'max_explore_min',  6.0),
        'wall_margin_m':    gp(aux_node, 'wall_margin_m',    0.35),
        'log_conf_thresh':  gp(aux_node, 'log_conf_thresh',  0.55),
        'obj_dedup_dist_m': gp(aux_node, 'obj_dedup_dist_m', 0.60),
        'cam_hfov_deg':     gp(aux_node, 'cam_hfov_deg',     62.0),
    }

    obj_log = ObjectLog(dedup_dist=params['obj_dedup_dist_m'])

    det_listener = DetectionListener(
        aux_node, obj_log, slam_node,
        log_conf=params['log_conf_thresh'],
        cam_hfov_deg=params['cam_hfov_deg'],
    )

    # Многопоточный executor
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(slam_node)
    executor.add_node(yolo_node)
    executor.add_node(aux_node)

    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    drone = sverk_interfaces.init(Nodename='full_mission')

    try:
        print('[Main] Ожидание телеметрии...')
        for _ in range(40):
            if slam_node.get_pose() is not None:
                break
            time.sleep(0.5)

        run_mission(drone, slam_node, obj_log, params)

    except KeyboardInterrupt:
        print('\n[Main] Прерывание. Посадка...')
        try:
            drone.controll.land(timeout=10.0)
        except Exception:
            pass
    finally:
        obj_log.print_summary()
        drone.close()
        executor.shutdown(timeout_sec=2.0)
        for n in (slam_node, yolo_node, aux_node):
            n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
