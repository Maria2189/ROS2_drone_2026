#!/usr/bin/env python3
import math
import time
from typing import List, Set, Dict, Tuple

import rclpy
from rclpy.node import Node

import sverk_interfaces
from aruco_det_loc.msg import MarkerArray


ALTITUDE = 0.5
SPEED = 0.15
TOLERANCE = 0.15
TIMEOUT = 80.0

# Если дрон ближе этого радиуса к маркеру, считаем маркер "пройденным"
VISIT_RADIUS = 0.35

# Сколько секунд считаем детекцию "свежей"
VISIBLE_TIMEOUT = 0.01

# Обзор по yaw, если не видно новых меток
SCAN_YAW_STEP = math.radians(45.0)
MAX_SCAN_STEPS = 8
SCAN_PAUSE = 1.0

# Координаты карты
MARKERS: Dict[int, Tuple[float, float]] = {
    64: (0.00, 0.00),
    1:  (0.80, 0.00),
    7:  (1.60, 0.00),

    62: (0.00, 0.80),
    51: (0.80, 0.80),
    60: (1.60, 0.80),

    81: (0.00, 1.60),
    61: (0.80, 1.60),
    50: (1.60, 1.60),
}


class VisibleMarkersWatcher(Node):
    def __init__(self):
        super().__init__("aruco_visible_markers_watcher")
        self.last_seen_ids: List[int] = []
        self.last_seen_time = 0.0
        self.create_subscription(MarkerArray, "/markers", self.cb_markers, 10)

    def cb_markers(self, msg: MarkerArray):
        ids = []
        # Делаем максимально терпимо к разным именам полей
        items = getattr(msg, "markers", [])
        for m in items:
            marker_id = None
            for field_name in ("id", "marker_id", "aruco_id"):
                if hasattr(m, field_name):
                    marker_id = int(getattr(m, field_name))
                    break
            if marker_id is not None:
                ids.append(marker_id)

        self.last_seen_ids = ids
        self.last_seen_time = time.monotonic()

    def get_fresh_visible_ids(self) -> List[int]:
        if time.monotonic() - self.last_seen_time > VISIBLE_TIMEOUT:
            return []
        return list(self.last_seen_ids)


def dist_xy(x1: float, y1: float, x2: float, y2: float) -> float:
    return math.hypot(x2 - x1, y2 - y1)


def print_state(drone, visible_ids, visited, target_id, note=""):
    t = drone.controll.get_telemetry(frame_id="map")
    print(
        f"{note} "
        f"mode={t.mode} armed={t.armed} "
        f"pos=({t.x:.2f}, {t.y:.2f}, {t.z:.2f}) yaw={t.yaw:.2f} "
        f"visible={visible_ids} visited={sorted(list(visited))} target={target_id}"
    )
    return t


def choose_target(current_x, current_y, visible_ids: List[int], visited: Set[int]):
    visible_known = [mid for mid in visible_ids if mid in MARKERS]
    visible_known.sort(key=lambda mid: dist_xy(current_x, current_y, *MARKERS[mid]))

    nearest_id = visible_known[0] if visible_known else None

    # Первая непосещённая видимая метка, отсортированная по расстоянию
    target_id = None
    for mid in visible_known:
        if mid not in visited:
            target_id = mid
            break

    return nearest_id, target_id, visible_known


def scan_for_new_markers(drone, watcher: VisibleMarkersWatcher, visited: Set[int]) -> bool:
    """
    Возвращает True, если во время обзора появились новые непосещённые метки.
    """
    telem = drone.controll.get_telemetry(frame_id="map")
    base_x, base_y, base_z = telem.x, telem.y, telem.z
    yaw0 = telem.yaw

    for i in range(MAX_SCAN_STEPS):
        yaw_target = yaw0 + (i + 1) * SCAN_YAW_STEP
        print(f"[scan] step {i+1}/{MAX_SCAN_STEPS}, yaw -> {yaw_target:.2f}")

        # Поворачиваемся на месте, не меняя x/y/z
        drone.controll.navigate_wait(
            x=base_x,
            y=base_y,
            z=base_z,
            yaw=yaw_target,
            speed=SPEED,
            frame_id="map",
            auto_arm=False,
            tolerance=TOLERANCE,
            timeout=TIMEOUT,
        )

        t_end = time.monotonic() + SCAN_PAUSE
        while time.monotonic() < t_end:
            rclpy.spin_once(watcher, timeout_sec=0.1)
            visible_ids = watcher.get_fresh_visible_ids()
            if any(mid in MARKERS and mid not in visited for mid in visible_ids):
                print(f"[scan] found new visible markers: {visible_ids}")
                return True

    return False


def main():
    rclpy.init()
    watcher = VisibleMarkersWatcher()

    drone = sverk_interfaces.init(Nodename="example_aruco_explore_visible")

    visited: Set[int] = set()
    current_target = None

    try:
        # Дать подписке чуть-чуть времени
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.0:
            rclpy.spin_once(watcher, timeout_sec=0.1)

        start = drone.controll.get_telemetry(frame_id="map")
        yaw = start.yaw

        # Взлёт на месте
        drone.controll.navigate_wait(
            x=start.x,
            y=start.y,
            z=ALTITUDE,
            yaw=yaw,
            speed=SPEED,
            frame_id="map",
            auto_arm=True,
            tolerance=TOLERANCE,
            timeout=TIMEOUT,
        )

        while True:
            # Обновляем подписку на /markers
            for _ in range(5):
                rclpy.spin_once(watcher, timeout_sec=0.1)

            telem = drone.controll.get_telemetry(frame_id="map")
            visible_ids = watcher.get_fresh_visible_ids()

            nearest_id, target_id, visible_known = choose_target(
                telem.x, telem.y, visible_ids, visited
            )

            # Ближайшую видимую считаем текущей/пройденной, если реально рядом с ней
            if nearest_id is not None:
                mx, my = MARKERS[nearest_id]
                d = dist_xy(telem.x, telem.y, mx, my)
                if d <= VISIT_RADIUS and nearest_id not in visited:
                    visited.add(nearest_id)
                    print(f"[visit] marker {nearest_id} marked as visited (distance={d:.2f})")

                    # после обновления visited пересчитаем target
                    nearest_id, target_id, visible_known = choose_target(
                        telem.x, telem.y, visible_ids, visited
                    )

            print_state(drone, visible_known, visited, target_id, note="[loop]")

            # Если видим новую цель — летим к ней
            if target_id is not None:
                tx, ty = MARKERS[target_id]
                current_target = target_id
                print(f"[go] target marker {target_id} -> ({tx:.2f}, {ty:.2f}, {ALTITUDE:.2f})")

                drone.controll.navigate_wait(
                    x=tx,
                    y=ty,
                    z=ALTITUDE,
                    yaw=telem.yaw,
                    speed=SPEED,
                    frame_id="map",
                    auto_arm=False,
                    tolerance=TOLERANCE,
                    timeout=TIMEOUT,
                )
                continue

            # Цели не видно: делаем обзор
            print("[info] no new visible unvisited markers, start scanning...")
            found = scan_for_new_markers(drone, watcher, visited)
            if found:
                continue

            # После полного обзора новых меток нет -> садимся
            print("[done] no new markers found after full scan, landing")
            land_resp = drone.controll.land(timeout=10.0)
            print("land:", land_resp.success, land_resp.message)
            break

    finally:
        drone.close()
        watcher.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()