#!/usr/bin/env python3
"""
maze_navigator.py — навигация по лабиринту для соревнований «SLAM и бортовой ИИ».

Алгоритм:
  1. Взлёт на рабочую высоту.
  2. Систематический обход лабиринта по ячейкам сетки 0.8 м.
     Движение запрещено сквозь описанные стены (словарь WALLS).
  3. При каждой остановке — распознавание объектов (YOLO).
  4. Обнаружение финиша («cheb_orange») → остановка и посадка.

Позиция отслеживается по запланированному маршруту, а не по телеметрии —
дрон летит в координаты ячейки напрямую, даже если ArUco временно не видит.

══════════════════════════════════════════════════════════════════
  КАК ДОБАВИТЬ СТЕНЫ:

  Словарь WALLS описывает рёбра, по которым НЕЛЬЗЯ перемещаться.
  Ключ   — ячейка-источник (col, row), 0-индексация, начало в (0,0).
  Значение — множество соседних ячеек, в которые ИЗ данной ячейки
              хода нет (стена блокирует это ребро).

  Пример: стена между ячейками (1,0) и (2,0):
      WALLS[(1, 0)].add((2, 0))
      WALLS[(2, 0)].add((1, 0))   # стена двусторонняя!

  Карта ArUco (из markers.txt):

    col:      0          1          2
             x=0.00     x=0.80     x=1.60
    row 2   ID 50      ID 61      ID 81     (y=1.60)
    row 1   ID 60      ID 51      ID 62     (y=0.80)
    row 0   ID  7      ID  1      ID 64     (y=0.00)  ← СТАРТ = (2,0)

  Оси координат:
    col увеличивается вправо  (+X в системе map)
    row увеличивается вперёд  (+Y в системе map)
══════════════════════════════════════════════════════════════════
"""

import json
import math
import time
from collections import defaultdict, deque
from typing import Dict, Optional, Set, Tuple, List

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

import sverk_interfaces

# ──────────────────────────────────────────────────────────────────────────────
# Параметры полёта
# ──────────────────────────────────────────────────────────────────────────────

ALTITUDE   = 0.6    # рабочая высота, м
SPEED      = 0.2    # скорость навигации, м/с (не более 1.0 по регламенту)
TOLERANCE  = 0.12   # допуск прихода в точку, м
TIMEOUT    = 60.0   # таймаут одного движения, с

# ──────────────────────────────────────────────────────────────────────────────
# Параметры сетки лабиринта
# ──────────────────────────────────────────────────────────────────────────────

CELL_M    = 0.8     # размер ячейки, м
GRID_COLS = 3       # 3 столбца: col 0,1,2  (X: 0.00, 0.80, 1.60)
GRID_ROWS = 3       # 3 строки:  row 0,1,2  (Y: 0.00, 0.80, 1.60)

ORIGIN_X  = 0.00    # X ячейки (col=0, row=0) = ArUco ID 7
ORIGIN_Y  = 0.00    # Y ячейки (col=0, row=0) = ArUco ID 7

# Стартовая ячейка — ArUco ID 64, координаты x=1.60, y=0.00
START_COL = 2
START_ROW = 0

# ──────────────────────────────────────────────────────────────────────────────
# СТЕНЫ ЛАБИРИНТА — заполните перед стартом!
#
# Формат: WALLS[(col, row)] = {(col_neighbour, row_neighbour), ...}
# Каждую стену нужно прописать ДВАЖДЫ (с обеих сторон).
# ──────────────────────────────────────────────────────────────────────────────

WALLS: Dict[Tuple[int, int], Set[Tuple[int, int]]] = defaultdict(set)

# ── ВСТАВЬТЕ СЮДА ВАШИ СТЕНЫ ─────────────────────────────────────────────────
#
# Пример:
# WALLS[(1, 0)].add((2, 0))
# WALLS[(2, 0)].add((1, 0))
#
# ─────────────────────────────────────────────────────────────────────────────


# ──────────────────────────────────────────────────────────────────────────────
# YOLO — интересующие классы
# ──────────────────────────────────────────────────────────────────────────────

CLASS_FINISH = "cheb_orange"   # Зона финиша — Чебурашка с апельсином
MIN_CONF_FINISH = 0.45


# ──────────────────────────────────────────────────────────────────────────────
# Геометрия сетки
# ──────────────────────────────────────────────────────────────────────────────

def cell_to_world(col: int, row: int) -> Tuple[float, float]:
    """Центр ячейки (col, row) → координаты map (x, y)."""
    return ORIGIN_X + col * CELL_M, ORIGIN_Y + row * CELL_M


def neighbors(col: int, row: int) -> List[Tuple[int, int]]:
    """Соседи ячейки (4-связность), не заблокированные стеной."""
    result = []
    for dc, dr in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
        nc, nr = col + dc, row + dr
        if 0 <= nc < GRID_COLS and 0 <= nr < GRID_ROWS:
            if (nc, nr) not in WALLS.get((col, row), set()):
                result.append((nc, nr))
    return result


def bfs_path(
    start: Tuple[int, int],
    goal: Tuple[int, int],
) -> Optional[List[Tuple[int, int]]]:
    """BFS от start к goal с учётом стен. Возвращает путь или None."""
    if start == goal:
        return [start]
    queue: deque = deque([[start]])
    seen: Set[Tuple[int, int]] = {start}
    while queue:
        path = queue.popleft()
        for nb in neighbors(*path[-1]):
            if nb not in seen:
                seen.add(nb)
                new_path = path + [nb]
                if nb == goal:
                    return new_path
                queue.append(new_path)
    return None


def next_unvisited_cell(
    current: Tuple[int, int],
    visited: Set[Tuple[int, int]],
) -> Optional[Tuple[int, int]]:
    """Ближайшая непосещённая ячейка (BFS по сетке). None если все посещены."""
    queue: deque = deque([current])
    seen: Set[Tuple[int, int]] = {current}
    while queue:
        cell = queue.popleft()
        if cell not in visited:
            return cell
        for nb in neighbors(*cell):
            if nb not in seen:
                seen.add(nb)
                queue.append(nb)
    return None


# ──────────────────────────────────────────────────────────────────────────────
# YOLO-watcher
# ──────────────────────────────────────────────────────────────────────────────

class YoloWatcher(Node):
    """Подписывается на /yolo/detections и хранит последние детекции."""

    def __init__(self):
        super().__init__("maze_yolo_watcher")
        self._detections: List[dict] = []
        self._stamp: float = 0.0
        self.create_subscription(String, "/yolo/detections", self._cb, 10)

    def _cb(self, msg: String) -> None:
        try:
            self._detections = json.loads(msg.data)
            self._stamp = time.monotonic()
        except Exception as e:
            self.get_logger().warn(f"YOLO JSON parse error: {e}")

    def get_detected_classes(self, max_age: float = 2.0) -> Set[str]:
        if time.monotonic() - self._stamp > max_age:
            return set()
        return {d["class"] for d in self._detections if float(d.get("conf", 0)) >= MIN_CONF_FINISH}

    def has_finish(self, max_age: float = 2.0) -> bool:
        if time.monotonic() - self._stamp > max_age:
            return False
        return any(
            d.get("class") == CLASS_FINISH and float(d.get("conf", 0)) >= MIN_CONF_FINISH
            for d in self._detections
        )


# ──────────────────────────────────────────────────────────────────────────────
# Вспомогательные функции навигации
# ──────────────────────────────────────────────────────────────────────────────

def spin_briefly(nodes: list, duration: float = 0.3, step: float = 0.05) -> None:
    """Даём узлам обработать очередь сообщений ROS."""
    t_end = time.monotonic() + duration
    while time.monotonic() < t_end:
        for node in nodes:
            rclpy.spin_once(node, timeout_sec=step)


def navigate(drone, x: float, y: float, z: float, yaw: float) -> bool:
    """
    Отправляет команду navigate_wait по абсолютным координатам map.
    Возвращает True при успехе, False при любой ошибке (без падения скрипта).
    Не использует телеметрию для определения текущей ячейки —
    просто летим в заданную точку.
    """
    try:
        drone.controll.navigate_wait(
            x=x,
            y=y,
            z=z,
            yaw=yaw,
            speed=SPEED,
            frame_id="map",
            auto_arm=True,
            tolerance=TOLERANCE,
            timeout=TIMEOUT,
        )
        print(f"  [pause] Пауза 10 с после прибытия в ({x:.2f}, {y:.2f})...")
        time.sleep(10.0)
        return True
    except TimeoutError:
        print(f"  [WARN] Таймаут при движении в ({x:.2f}, {y:.2f}). Продолжаем маршрут.")
        return False
    except RuntimeError as e:
        print(f"  [WARN] RuntimeError: {e}. Повтор через 1 с...")
        time.sleep(1.0)
        try:
            drone.controll.navigate_wait(
                x=x, y=y, z=z, yaw=yaw,
                speed=SPEED, frame_id="map",
                auto_arm=True, tolerance=TOLERANCE, timeout=TIMEOUT,
            )
            print(f"  [pause] Пауза 10 с после прибытия в ({x:.2f}, {y:.2f})...")
            time.sleep(10.0)
            return True
        except (TimeoutError, RuntimeError) as e2:
            print(f"  [WARN] Повтор не удался: {e2}. Продолжаем маршрут.")
            return False


def fly_to_cell(
    drone,
    col: int,
    row: int,
    yaw: float,
    nodes: list,
    yolo: YoloWatcher,
) -> bool:
    """
    Летим в центр ячейки (col, row) по абсолютным координатам.
    Не требует видимости ArUco — просто задаём целевые координаты.
    Возвращает True если обнаружен финиш.
    """
    wx, wy = cell_to_world(col, row)
    print(f"  → ячейка ({col},{row})  world=({wx:.2f}, {wy:.2f})")

    navigate(drone, wx, wy, ALTITUDE, yaw)

    # Даём YOLO время увидеть объекты после остановки
    spin_briefly(nodes, duration=0.8)

    classes = yolo.get_detected_classes()
    if classes:
        print(f"    YOLO в ячейке ({col},{row}): {classes}")

    return yolo.has_finish()


def scan_yaw(drone, nodes: list, yolo: YoloWatcher, steps: int = 4) -> bool:
    """
    Повороты на месте для лучшего обзора.
    Возвращает True если финиш обнаружен.
    """
    telem = drone.controll.get_telemetry(frame_id="map")
    yaw_step = 2 * math.pi / steps

    for i in range(steps):
        new_yaw = telem.yaw + (i + 1) * yaw_step
        try:
            drone.controll.navigate_wait(
                x=telem.x, y=telem.y, z=ALTITUDE,
                yaw=new_yaw, speed=SPEED, frame_id="map",
                auto_arm=True, tolerance=TOLERANCE, timeout=TIMEOUT,
            )
        except (TimeoutError, RuntimeError) as e:
            print(f"  [WARN] scan_yaw шаг {i+1}: {e}")
        spin_briefly(nodes, duration=0.4)
        if yolo.has_finish():
            return True

    return False


# ──────────────────────────────────────────────────────────────────────────────
# Основная логика миссии
# ──────────────────────────────────────────────────────────────────────────────

def main() -> None:
    rclpy.init()

    yolo = YoloWatcher()
    drone = sverk_interfaces.init(Nodename="maze_navigator")
    helper_nodes = [yolo]

    # ── Шаг 0. Инициализация ────────────────────────────────────────────────
    print("[init] Ожидание телеметрии и YOLO...")
    spin_briefly(helper_nodes, duration=3.0)

    telem = drone.controll.get_telemetry(frame_id="map")
    print(f"[init] Стартовая позиция: x={telem.x:.2f} y={telem.y:.2f} z={telem.z:.2f}")
    print(f"[init] Стартовая ячейка задана вручную: ({START_COL}, {START_ROW})")

    # ── Шаг 1. Взлёт ────────────────────────────────────────────────────────
    print("[takeoff] Взлёт...")
    navigate(drone, telem.x, telem.y, ALTITUDE, telem.yaw)
    spin_briefly(helper_nodes, duration=1.0)
    print("[takeoff] Взлёт выполнен.")

    # ── Шаг 2. Систематический обход лабиринта ──────────────────────────────
    # current_cell отслеживается по запланированному маршруту,
    # а не по телеметрии — дрон всегда летит в координаты ячейки напрямую.
    current_cell: Tuple[int, int] = (START_COL, START_ROW)
    visited: Set[Tuple[int, int]] = {current_cell}
    detected_objects: Dict[str, List[Tuple[int, int]]] = defaultdict(list)

    print(f"[explore] Начало обхода лабиринта со старта {current_cell}.")
    mission_done = False

    while not mission_done:
        spin_briefly(helper_nodes, duration=0.2)

        # Проверяем финиш в текущей ячейке
        classes = yolo.get_detected_classes()
        for cls in classes:
            if current_cell not in detected_objects[cls]:
                detected_objects[cls].append(current_cell)
                print(f"[yolo] «{cls}» в ячейке {current_cell}")

        if yolo.has_finish():
            print(f"[FINISH] cheb_orange в ячейке {current_cell}!")
            mission_done = True
            break

        # Находим следующую непосещённую ячейку
        next_cell = next_unvisited_cell(current_cell, visited)

        if next_cell is None:
            print("[explore] Все ячейки посещены. Финальное сканирование...")
            if scan_yaw(drone, helper_nodes, yolo, steps=8):
                print("[FINISH] Финиш обнаружен при финальном сканировании!")
                mission_done = True
            else:
                print("[explore] Финиш не найден. Посадка.")
            break

        # Строим путь к цели (BFS с учётом стен)
        path = bfs_path(current_cell, next_cell)

        if path is None:
            print(f"[explore] Ячейка {next_cell} недостижима (стены). Пропускаем.")
            visited.add(next_cell)
            continue

        # Летим по шагам пути
        for step_cell in path[1:]:   # первая ячейка — текущая позиция
            # Разворачиваем нос дрона в сторону движения
            sc_x, sc_y = cell_to_world(*step_cell)
            cur_x, cur_y = cell_to_world(*current_cell)
            move_yaw = math.atan2(sc_y - cur_y, sc_x - cur_x)

            finish_seen = fly_to_cell(drone, step_cell[0], step_cell[1], move_yaw, helper_nodes, yolo)

            # Считаем ячейку посещённой по факту отправки команды,
            # независимо от того, долетел ли дрон точно в центр.
            current_cell = step_cell
            visited.add(current_cell)

            if finish_seen:
                print(f"[FINISH] cheb_orange в ячейке {current_cell}!")
                mission_done = True
                break

        # Каждые 3 ячейки — поворот на месте для лучшего обзора у стен
        if not mission_done and len(visited) % 3 == 0:
            if scan_yaw(drone, helper_nodes, yolo, steps=4):
                print(f"[FINISH] Финиш при сканировании в ячейке {current_cell}!")
                mission_done = True

    # ── Шаг 3. Посадка ──────────────────────────────────────────────────────
    print("[land] Посадка...")
    land_resp = drone.controll.land(timeout=15.0)
    print(f"[land] success={land_resp.success}  message={land_resp.message}")

    # ── Итоговый отчёт ───────────────────────────────────────────────────────
    print("\n══════ ИТОГОВЫЙ ОТЧЁТ ══════")
    print(f"  Посещено ячеек: {len(visited)} / {GRID_COLS * GRID_ROWS}")
    for cls, cells in detected_objects.items():
        print(f"  «{cls}» обнаружен в: {cells}")
    print(f"  СТАТУС: {'ФИНИШ найден ✓' if mission_done else 'Финиш не найден'}")
    print("═══════════════════════════\n")

    drone.close()
    yolo.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()