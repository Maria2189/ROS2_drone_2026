#!/usr/bin/env python3
import math
import time
from collections import defaultdict
from typing import Dict, List, Optional, Set, Tuple

import rclpy
from rclpy.node import Node

import sverk_interfaces
from aruco_det_loc.msg import MarkerArray


ALTITUDE = 0.5
SPEED = 0.15
TOLERANCE = 0.15
TIMEOUT = 60.0

# Если дрон ближе этого радиуса к маркеру карты, считаем, что он "у" этого маркера
VISIT_RADIUS = 0.50

# Сколько секунд считаем детекцию "свежей"
VISIBLE_TIMEOUT = 1.5

# Обзор по yaw, если не видно новых меток
SCAN_YAW_STEP = math.radians(45.0)
MAX_SCAN_STEPS = 8
SCAN_PAUSE = 1.0


def dist_xy(x1: float, y1: float, x2: float, y2: float) -> float:
    return math.hypot(x2 - x1, y2 - y1)


def extract_marker_id(marker_msg) -> Optional[int]:
    for field_name in ("id", "marker_id", "aruco_id"):
        if hasattr(marker_msg, field_name):
            try:
                return int(getattr(marker_msg, field_name))
            except Exception:
                return None
    return None


def extract_marker_xy(marker_msg) -> Optional[Tuple[float, float]]:
    """
    Пытаемся максимально терпимо достать x,y из MarkerArray map_markers.
    Точного .msg файла у нас здесь нет, поэтому делаем несколько вариантов.
    """
    # Вариант 1: marker.pose.position.x/y
    pose = getattr(marker_msg, "pose", None)
    if pose is not None:
        position = getattr(pose, "position", None)
        if position is not None and hasattr(position, "x") and hasattr(position, "y"):
            try:
                return float(position.x), float(position.y)
            except Exception:
                pass

    # Вариант 2: marker.center.pose.position.x/y
    center = getattr(marker_msg, "center", None)
    if center is not None:
        pose2 = getattr(center, "pose", None)
        if pose2 is not None:
            position2 = getattr(pose2, "position", None)
            if position2 is not None and hasattr(position2, "x") and hasattr(position2, "y"):
                try:
                    return float(position2.x), float(position2.y)
                except Exception:
                    pass

    # Вариант 3: marker.x / marker.y
    if hasattr(marker_msg, "x") and hasattr(marker_msg, "y"):
        try:
            return float(marker_msg.x), float(marker_msg.y)
        except Exception:
            pass

    return None


class VisibleMarkersWatcher(Node):
    def __init__(self):
        super().__init__("aruco_visible_markers_watcher")
        self.last_seen_ids: List[int] = []
        self.last_seen_time = 0.0
        self.create_subscription(MarkerArray, "/markers", self.cb_markers, 10)

    def cb_markers(self, msg: MarkerArray):
        ids = []
        items = getattr(msg, "markers", [])
        for m in items:
            marker_id = extract_marker_id(m)
            if marker_id is not None:
                ids.append(marker_id)

        self.last_seen_ids = ids
        self.last_seen_time = time.monotonic()

    def get_fresh_visible_ids(self) -> List[int]:
        if time.monotonic() - self.last_seen_time > VISIBLE_TIMEOUT:
            return []
        return list(self.last_seen_ids)


class MapMarkersWatcher(Node):
    def __init__(self):
        super().__init__("aruco_map_markers_watcher")
        self.map_xy: Dict[int, Tuple[float, float]] = {}
        self.create_subscription(MarkerArray, "/map_markers", self.cb_map_markers, 10)

    def cb_map_markers(self, msg: MarkerArray):
        result: Dict[int, Tuple[float, float]] = {}
        items = getattr(msg, "markers", [])
        for m in items:
            marker_id = extract_marker_id(m)
            xy = extract_marker_xy(m)
            if marker_id is not None and xy is not None:
                result[marker_id] = xy

        if result:
            self.map_xy = result


def nearest_map_marker(current_x: float, current_y: float, map_xy: Dict[int, Tuple[float, float]]):
    best_id = None
    best_d = float("inf")
    for mid, (mx, my) in map_xy.items():
        d = dist_xy(current_x, current_y, mx, my)
        if d < best_d:
            best_d = d
            best_id = mid
    return best_id, best_d


def choose_target(
    current_x: float,
    current_y: float,
    visible_ids: List[int],
    visited: Set[int],
    map_xy: Dict[int, Tuple[float, float]],
    current_marker_id: Optional[int],
    confirmed_edges: Dict[int, Set[int]],
):
    visible_known = [mid for mid in visible_ids if mid in map_xy]
    visible_known.sort(key=lambda mid: dist_xy(current_x, current_y, *map_xy[mid]))

    nearest_visible_id = visible_known[0] if visible_known else None

    # 1) Предпочитаем новую реально видимую метку, но не текущую под дроном
    for mid in visible_known:
        if mid == current_marker_id:
            continue
        if mid not in visited:
            return nearest_visible_id, mid, visible_known, "visible"

    # 2) Иначе можно лететь только по ранее подтверждённому переходу
    if current_marker_id is not None:
        safe_candidates = [
            mid for mid in confirmed_edges.get(current_marker_id, set())
            if mid in map_xy and mid not in visited and mid != current_marker_id
        ]
        safe_candidates.sort(key=lambda mid: dist_xy(current_x, current_y, *map_xy[mid]))
        if safe_candidates:
            return nearest_visible_id, safe_candidates[0], visible_known, "confirmed_edge"

    return nearest_visible_id, None, visible_known, "none"


def print_state(drone, visible_ids, visited, current_marker_id, target_id, target_mode, confirmed_edges, note=""):
    t = drone.controll.get_telemetry(frame_id="map")
    current_edges = sorted(list(confirmed_edges.get(current_marker_id, set()))) if current_marker_id is not None else []
    print(
        f"{note} "
        f"mode={t.mode} armed={t.armed} "
        f"pos=({t.x:.2f}, {t.y:.2f}, {t.z:.2f}) yaw={t.yaw:.2f} "
        f"visible={visible_ids} "
        f"visited={sorted(list(visited))} "
        f"current={current_marker_id} "
        f"target={target_id} target_mode={target_mode} "
        f"confirmed_from_current={current_edges}"
    )
    return t


def scan_for_new_markers(
    drone,
    visible_watcher: VisibleMarkersWatcher,
    map_watcher: MapMarkersWatcher,
    visited: Set[int],
    current_marker_id: Optional[int],
    confirmed_edges: Dict[int, Set[int]],
) -> bool:
    """
    Возвращает True, если во время обзора появились:
    - новые непосещённые видимые метки, или
    - новые подтверждённые переходы от текущей метки.
    """
    telem = drone.controll.get_telemetry(frame_id="map")
    base_x, base_y, base_z = telem.x, telem.y, telem.z
    yaw0 = telem.yaw

    for i in range(MAX_SCAN_STEPS):
        yaw_target = yaw0 + (i + 1) * SCAN_YAW_STEP
        print(f"[scan] step {i+1}/{MAX_SCAN_STEPS}, yaw -> {yaw_target:.2f}")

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
            rclpy.spin_once(visible_watcher, timeout_sec=0.1)
            rclpy.spin_once(map_watcher, timeout_sec=0.0)

            visible_ids = visible_watcher.get_fresh_visible_ids()
            visible_known = [mid for mid in visible_ids if mid in map_watcher.map_xy]

            if current_marker_id is not None:
                for mid in visible_known:
                    if mid != current_marker_id:
                        confirmed_edges[current_marker_id].add(mid)
                        confirmed_edges[mid].add(current_marker_id)

            if any(mid not in visited for mid in visible_known if mid != current_marker_id):
                print(f"[scan] found new visible markers: {visible_known}")
                return True

    return False


def main():
    rclpy.init()
    visible_watcher = VisibleMarkersWatcher()
    map_watcher = MapMarkersWatcher()

    drone = sverk_interfaces.init(Nodename="example_aruco_explore_visible")

    visited: Set[int] = set()
    confirmed_edges: Dict[int, Set[int]] = defaultdict(set)

    try:
        # Дать подпискам время получить /map_markers и /markers
        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.0:
            rclpy.spin_once(visible_watcher, timeout_sec=0.1)
            rclpy.spin_once(map_watcher, timeout_sec=0.1)

        if not map_watcher.map_xy:
            print("[fatal] /map_markers is empty; cannot navigate without aruco_map")
            return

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
            for _ in range(5):
                rclpy.spin_once(visible_watcher, timeout_sec=0.1)
                rclpy.spin_once(map_watcher, timeout_sec=0.0)

            telem = drone.controll.get_telemetry(frame_id="map")
            visible_ids = visible_watcher.get_fresh_visible_ids()
            map_xy = map_watcher.map_xy

            current_marker_id, current_marker_d = nearest_map_marker(telem.x, telem.y, map_xy)
            if current_marker_id is not None and current_marker_d <= VISIT_RADIUS:
                if current_marker_id not in visited:
                    visited.add(current_marker_id)
                    print(f"[visit] marker {current_marker_id} marked as visited (distance={current_marker_d:.2f})")
            else:
                current_marker_id = None

            # подтверждаем рёбра только по факту одновременной видимости
            visible_known = [mid for mid in visible_ids if mid in map_xy]
            if current_marker_id is not None:
                for mid in visible_known:
                    if mid != current_marker_id:
                        confirmed_edges[current_marker_id].add(mid)
                        confirmed_edges[mid].add(current_marker_id)

            nearest_visible_id, target_id, visible_known, target_mode = choose_target(
                telem.x, telem.y, visible_ids, visited, map_xy, current_marker_id, confirmed_edges
            )

            print_state(
                drone,
                visible_known,
                visited,
                current_marker_id,
                target_id,
                target_mode,
                confirmed_edges,
                note="[loop]",
            )

            if target_id is not None:
                tx, ty = map_xy[target_id]
                print(f"[go] target marker {target_id} ({target_mode}) -> ({tx:.2f}, {ty:.2f}, {ALTITUDE:.2f})")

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

            print("[info] no safe target now, start scanning...")
            found = scan_for_new_markers(
                drone, visible_watcher, map_watcher, visited, current_marker_id, confirmed_edges
            )
            if found:
                continue

            print("[done] no new visible markers and no confirmed safe transitions left, landing")
            land_resp = drone.controll.land(timeout=10.0)
            print("land:", land_resp.success, land_resp.message)
            break

    finally:
        drone.close()
        visible_watcher.destroy_node()
        map_watcher.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()