#!/usr/bin/env python3
"""
maze_navigator.py — навигация по лабиринту для соревнований «SLAM и бортовой ИИ».

Алгоритм:
  1. Взлёт на рабочую высоту.
  2. Нахождение стартовой зоны (детекция «cheburashka» через YOLO).
  3. Систематический обход лабиринта по ячейкам сетки 0.8 м.
     Движение запрещено сквозь описанные стены (словарь WALLS).
  4. При каждой остановке — распознавание объектов (YOLO).
  5. Обнаружение финиша («cheb_orange») → остановка и посадка.

Зависимости (уже есть в репозитории):
  - sverk_interfaces   (navigate_wait, get_telemetry, land)
  - aruco_det_loc.msg  (MarkerArray)   — для локализации по ArUco
  - /yolo/detections   (std_msgs/String) — детекции YOLO-нод

══════════════════════════════════════════════════════════════════
  КАК ДОБАВИТЬ СТЕНЫ:

  Словарь WALLS описывает рёбра, по которым НЕЛЬЗЯ перемещаться.
  Ключ   — ячейка-источник (col, row), 0-индексация, начало в (0,0).
  Значение — множество соседних ячеек, в которые ИЗ данной ячейки
              хода нет (стена блокирует это ребро).

  Пример: стена между ячейками (1,0) и (2,0):
      WALLS[(1, 0)].add((2, 0))
      WALLS[(2, 0)].add((1, 0))   # стена двусторонняя!

  Оси координат:
    col увеличивается вправо  (+X в системе map)
    row увеличивается вперёд  (+Y в системе map)
    Ячейка (0,0) — левый нижний угол арены.

  Размер лабиринта задаётся GRID_COLS × GRID_ROWS.
  Физический размер ячейки — CELL_M = 0.8 м.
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
from aruco_det_loc.msg import MarkerArray

import sverk_interfaces

# ──────────────────────────────────────────────────────────────────────────────
# Параметры полёта
# ──────────────────────────────────────────────────────────────────────────────

ALTITUDE   = 0.7    # рабочая высота, м (ниже верхнего края стен 1.2 м)
SPEED      = 0.3    # скорость навигации, м/с (не более 1.0 по регламенту)
TOLERANCE  = 0.12   # допуск прихода в точку, м
TIMEOUT    = 60.0   # таймаут одного движения, с

# ──────────────────────────────────────────────────────────────────────────────
# Параметры сетки лабиринта
# ──────────────────────────────────────────────────────────────────────────────

CELL_M    = 0.8     # размер ячейки, м
GRID_COLS = 3       # 3 столбца: col 0,1,2  (X: 0.00, 0.80, 1.60)
GRID_ROWS = 3       # 3 строки:  row 0,1,2  (Y: 0.00, 0.80, 1.60)

# Смещение (0,0) ячейки в системе координат map (левый нижний угол арены).
# Уточните после калибровки ArUco-карты!
ORIGIN_X = 0.00     # X маркера ячейки (0,0) = ArUco ID 7
ORIGIN_Y = 0.00     # Y маркера ячейки (0,0) = ArUco ID 7

# ──────────────────────────────────────────────────────────────────────────────
# СТЕНЫ ЛАБИРИНТА — заполните перед стартом!
#
# Формат: WALLS[(col, row)] = {(col_neighbour, row_neighbour), ...}
# Каждую стену нужно прописать ДВАЖДЫ (с обеих сторон).
#
# Пример ниже показывает пустой лабиринт (стен нет).
# Добавьте реальные стены, как только станет известна конфигурация.
# ──────────────────────────────────────────────────────────────────────────────

WALLS: Dict[Tuple[int, int], Set[Tuple[int, int]]] = defaultdict(set)

# Стена между ID 1 (1,0) и ID 64 (2,0)
WALLS[(1, 0)].add((2, 0))
WALLS[(2, 0)].add((1, 0))

# Стена между ID 50 (0,2) и ID 61 (1,2)
WALLS[(0, 2)].add((1, 2))
WALLS[(1, 2)].add((0, 2))

# ──────────────────────────────────────────────────────────────────────────────
# YOLO — интересующие классы
# ──────────────────────────────────────────────────────────────────────────────

CLASS_START  = "cheburashka"    # Зона старта — Чебурашка
CLASS_FINISH = "cheb_orange"    # Зона финиша — Чебурашка с апельсином
CLASS_ORANGE = "orange"         # Просто апельсин (информационно)

MIN_CONF_START  = 0.45   # минимальная уверенность для определения старта
MIN_CONF_FINISH = 0.45   # минимальная уверенность для определения финиша

# ──────────────────────────────────────────────────────────────────────────────
# Утилиты: геометрия сетки
# ──────────────────────────────────────────────────────────────────────────────

def cell_to_world(col: int, row: int) -> Tuple[float, float]:
    """Центр ячейки (col, row) → координаты в системе map (x, y)."""
    x = ORIGIN_X + col * CELL_M
    y = ORIGIN_Y + row * CELL_M
    return x, y


def world_to_cell(x: float, y: float) -> Tuple[int, int]:
    """Координаты в системе map → ближайшая ячейка (col, row)."""
    col = round((x - ORIGIN_X) / CELL_M)
    row = round((y - ORIGIN_Y) / CELL_M)
    # ограничиваем по размеру сетки
    col = max(0, min(GRID_COLS - 1, col))
    row = max(0, min(GRID_ROWS - 1, row))
    return col, row


def neighbors(col: int, row: int) -> List[Tuple[int, int]]:
    """Все валидные соседи ячейки (4-связность), не заблокированные стеной."""
    result = []
    for dc, dr in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
        nc, nr = col + dc, row + dr
        if 0 <= nc < GRID_COLS and 0 <= nr < GRID_ROWS:
            # проверяем стену
            if (nc, nr) not in WALLS.get((col, row), set()):
                result.append((nc, nr))
    return result


def bfs_path(
    start: Tuple[int, int],
    goal: Tuple[int, int],
    visited_cells: Set[Tuple[int, int]],
) -> Optional[List[Tuple[int, int]]]:
    """
    BFS от start к goal.
    Возвращает список ячеек (путь включая start и goal) или None.
    Незагороженные стеной переходы разрешены даже к посещённым ячейкам
    (нужны как промежуточные точки маршрута).
    """
    if start == goal:
        return [start]

    queue: deque = deque([[start]])
    seen: Set[Tuple[int, int]] = {start}

    while queue:
        path = queue.popleft()
        cell = path[-1]
        for nb in neighbors(*cell):
            if nb not in seen:
                seen.add(nb)
                new_path = path + [nb]
                if nb == goal:
                    return new_path
                queue.append(new_path)

    return None  # недостижимо


def next_unvisited_cell(
    current: Tuple[int, int],
    visited: Set[Tuple[int, int]],
) -> Optional[Tuple[int, int]]:
    """
    Находит ближайшую непосещённую ячейку (по числу шагов BFS).
    Возвращает None, если все ячейки посещены.
    """
    # BFS по всему полю, останавливаемся на первой непосещённой
    queue: deque = deque([(current, 0)])
    seen: Set[Tuple[int, int]] = {current}

    while queue:
        cell, steps = queue.popleft()
        if cell not in visited:
            return cell
        for nb in neighbors(*cell):
            if nb not in seen:
                seen.add(nb)
                queue.append((nb, steps + 1))

    return None  # всё посещено


# ──────────────────────────────────────────────────────────────────────────────
# ROS-узел слежения за YOLO-детекциями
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
        """Возвращает множество классов из последних детекций (не старше max_age с)."""
        if time.monotonic() - self._stamp > max_age:
            return set()
        return {
            d["class"]
            for d in self._detections
            if float(d.get("conf", 0)) >= MIN_CONF_START
        }

    def has_finish(self, max_age: float = 2.0) -> bool:
        """True, если в кадре есть «cheb_orange» с достаточной уверенностью."""
        if time.monotonic() - self._stamp > max_age:
            return False
        return any(
            d.get("class") == CLASS_FINISH and float(d.get("conf", 0)) >= MIN_CONF_FINISH
            for d in self._detections
        )

    def has_start(self, max_age: float = 2.0) -> bool:
        """True, если в кадре есть «cheburashka» (старт)."""
        if time.monotonic() - self._stamp > max_age:
            return False
        return any(
            d.get("class") == CLASS_START and float(d.get("conf", 0)) >= MIN_CONF_START
            for d in self._detections
        )


# ──────────────────────────────────────────────────────────────────────────────
# Вспомогательные функции навигации
# ──────────────────────────────────────────────────────────────────────────────

def spin_briefly(nodes: list, duration: float = 0.3, step: float = 0.05) -> None:
    """Даём всем узлам обработать сообщения из очереди."""
    t_end = time.monotonic() + duration
    while time.monotonic() < t_end:
        for node in nodes:
            rclpy.spin_once(node, timeout_sec=step)


def fly_to_cell(
    drone,
    col: int,
    row: int,
    yaw: float,
    nodes: list,
    yolo: YoloWatcher,
) -> bool:
    """
    Летим в центр ячейки (col, row).
    Возвращает True, если во время полёта или после прибытия обнаружен финиш.
    """
    wx, wy = cell_to_world(col, row)
    print(f"  → ячейка ({col},{row})  world=({wx:.2f}, {wy:.2f})")

    try:
        drone.controll.navigate_wait(
            x=wx,
            y=wy,
            z=ALTITUDE,
            yaw=yaw,
            speed=SPEED,
            frame_id="map",
            auto_arm=False,
            tolerance=TOLERANCE,
            timeout=TIMEOUT,
        )
    except TimeoutError:
        # Дрон не достиг точки за отведённое время.
        # Возможные причины: физическое препятствие (стена), потеря ArUco,
        # просадка батареи. Продолжаем миссию с текущей позиции.
        telem = drone.controll.get_telemetry(frame_id="map")
        actual_cell = world_to_cell(telem.x, telem.y)
        print(f"  [WARN] Таймаут! Дрон остался в {actual_cell} вместо ({col},{row}).")
        print(f"         Если это повторяется — проверьте ORIGIN_X/ORIGIN_Y и стены.")
        # Возвращаем False: финиш не обнаружен, продолжаем обход
        return False

    # Даём YOLO время увидеть объекты
    spin_briefly(nodes, duration=0.6)

    # Логируем детекции в текущей ячейке
    classes = yolo.get_detected_classes()
    if classes:
        print(f"    YOLO в ячейке ({col},{row}): {classes}")

    return yolo.has_finish()


def scan_yaw(drone, nodes: list, yolo: YoloWatcher, steps: int = 4) -> bool:
    """
    Повороты на месте для лучшего обзора (особенно у стен).
    Возвращает True, если финиш обнаружен в процессе сканирования.
    """
    telem = drone.controll.get_telemetry(frame_id="map")
    base_yaw = telem.yaw
    yaw_step = 2 * math.pi / steps

    for i in range(steps):
        new_yaw = base_yaw + (i + 1) * yaw_step
        drone.controll.navigate_wait(
            x=telem.x,
            y=telem.y,
            z=ALTITUDE,
            yaw=new_yaw,
            speed=SPEED,
            frame_id="map",
            auto_arm=False,
            tolerance=TOLERANCE,
            timeout=TIMEOUT,
        )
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

    # ── Шаг 0. Ждём первых данных о позиции ─────────────────────────────────
    print("[init] Ожидание телеметрии и YOLO...")
    spin_briefly(helper_nodes, duration=3.0)

    telem = drone.controll.get_telemetry(frame_id="map")
    print(f"[init] Стартовая позиция: x={telem.x:.2f} y={telem.y:.2f} z={telem.z:.2f}")

    start_cell = world_to_cell(telem.x, telem.y)
    print(f"[init] Стартовая ячейка: {start_cell}")

    # ── Шаг 1. Взлёт ────────────────────────────────────────────────────────
    print("[takeoff] Взлёт...")
    drone.controll.navigate_wait(
        x=telem.x,
        y=telem.y,
        z=ALTITUDE,
        yaw=telem.yaw,
        speed=SPEED,
        frame_id="map",
        auto_arm=True,      # армируем и взлетаем
        tolerance=TOLERANCE,
        timeout=TIMEOUT,
    )
    spin_briefly(helper_nodes, duration=1.0)
    print("[takeoff] Взлёт выполнен.")

    # ── Шаг 2. Поиск стартовой зоны (Чебурашка) ────────────────────────────
    print("[start_search] Поиск зоны старта (Чебурашка)...")
    start_found_cell: Optional[Tuple[int, int]] = None

    # Сразу смотрим: видим ли Чебурашку с текущей позиции
    spin_briefly(helper_nodes, duration=1.0)
    if yolo.has_start():
        start_found_cell = start_cell
        print(f"[start_search] Чебурашка видна! Ячейка старта: {start_found_cell}")

    # ── Шаг 3. Систематический обход лабиринта ──────────────────────────────
    visited: Set[Tuple[int, int]] = set()
    current_cell = start_cell
    visited.add(current_cell)

    # Запоминаем, где встретили стартовый и финишный объекты
    detected_objects: Dict[str, List[Tuple[int, int]]] = defaultdict(list)

    print("[explore] Начало обхода лабиринта.")
    mission_done = False

    while not mission_done:
        spin_briefly(helper_nodes, duration=0.2)

        # ── Проверяем финиш в текущей ячейке ──────────────────────────────
        classes = yolo.get_detected_classes()
        for cls in classes:
            if current_cell not in detected_objects[cls]:
                detected_objects[cls].append(current_cell)
                print(f"[yolo] Объект «{cls}» зафиксирован в ячейке {current_cell}")

        if yolo.has_finish():
            print(f"[FINISH] Обнаружена зона финиша (cheb_orange) в ячейке {current_cell}!")
            mission_done = True
            break

        # ── Находим следующую непосещённую ячейку ─────────────────────────
        next_cell = next_unvisited_cell(current_cell, visited)

        if next_cell is None:
            # Все ячейки посещены — делаем финальное сканирование
            print("[explore] Все ячейки посещены. Финальное сканирование...")
            if scan_yaw(drone, helper_nodes, yolo, steps=8):
                print("[FINISH] Финиш обнаружен при финальном сканировании!")
                mission_done = True
            else:
                print("[explore] Финиш не найден. Миссия завершена (посадка).")
            break

        # ── Строим путь к следующей цели ──────────────────────────────────
        path = bfs_path(current_cell, next_cell, visited)

        if path is None:
            print(f"[explore] Ячейка {next_cell} недостижима (стены). Пропускаем.")
            visited.add(next_cell)   # помечаем недостижимую, чтобы не зацикливаться
            continue

        # ── Летим по пути ─────────────────────────────────────────────────
        telem = drone.controll.get_telemetry(frame_id="map")
        current_yaw = telem.yaw

        for step_cell in path[1:]:   # первая ячейка — текущая позиция
            # Доворачиваем морду в сторону движения для лучшего обзора
            sc_x, sc_y = cell_to_world(*step_cell)
            cur_x, cur_y = cell_to_world(*current_cell)
            move_yaw = math.atan2(sc_y - cur_y, sc_x - cur_x)

            finish_seen = fly_to_cell(drone, step_cell[0], step_cell[1], move_yaw, helper_nodes, yolo)
            current_cell = step_cell
            visited.add(current_cell)

            if finish_seen:
                print(f"[FINISH] Обнаружена зона финиша (cheb_orange) в ячейке {current_cell}!")
                mission_done = True
                break

        # ── Сканирование на месте если финиш ещё не найден ───────────────
        if not mission_done and len(visited) % 3 == 0:
            # Каждые 3 ячейки делаем поворот на месте для лучшего обзора
            if scan_yaw(drone, helper_nodes, yolo, steps=4):
                print(f"[FINISH] Финиш обнаружен при сканировании в ячейке {current_cell}!")
                mission_done = True

    # ── Шаг 4. Посадка ──────────────────────────────────────────────────────
    print("[land] Выполняем посадку...")
    land_resp = drone.controll.land(timeout=15.0)
    print(f"[land] Результат: success={land_resp.success}  message={land_resp.message}")

    # ── Итоговый отчёт ───────────────────────────────────────────────────────
    print("\n══════ ИТОГОВЫЙ ОТЧЁТ ══════")
    print(f"  Посещено ячеек: {len(visited)} / {GRID_COLS * GRID_ROWS}")
    for cls, cells in detected_objects.items():
        print(f"  «{cls}» обнаружен в: {cells}")
    if mission_done:
        print("  СТАТУС: ФИНИШ найден ✓")
    else:
        print("  СТАТУС: Финиш не найден (истощены ячейки или время).")
    print("═══════════════════════════\n")

    # ── Завершение ───────────────────────────────────────────────────────────
    drone.close()
    yolo.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()