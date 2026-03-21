"""
Пример: полёт по квадрату в плоскости map с возвратом в стартовую точку.

Использует navigate_wait через drone.controll.navigate_wait().
"""

import time
import sverk_interfaces

side = 1.0  # длина стороны квадрата, м
z = 1.0     # высота полёта, м

drone = sverk_interfaces.init(Nodename="example_square_mission")
try:
    # Берём текущую позицию как нулевую точку квадрата (map).
    start = drone.controll.get_telemetry(frame_id="map")
    x0, y0 = start.x, start.y

    # Взлёт / набор высоты над стартовой точкой.
    drone.controll.navigate_wait(
        x=x0,
        y=y0,
        z=z,
        yaw=start.yaw,
        speed=0.5,
        frame_id="map",
        auto_arm=True,
        tolerance=0.25,
        timeout=60.0,
    )

    # Проход по квадрату: (0,0) -> (L,0) -> (L,L) -> (0,L) -> (0,0)
    waypoints = [
        (x0 + side, y0),
        (x0 + side, y0 + side),
        (x0, y0 + side),
        (x0, y0),
    ]

    for i, (x, y) in enumerate(waypoints, start=1):
        print(f"Сторона {i}: целевая точка ({x:.2f}, {y:.2f}, {z:.2f})")
        drone.controll.navigate_wait(
            x=x,
            y=y,
            z=z,
            yaw=start.yaw,
            speed=0.5,
            frame_id="map",
            auto_arm=False,
            tolerance=0.25,
            timeout=60.0,
        )
        time.sleep(1.0)

    # Посадка после завершения квадрата.
    drone.controll.land(timeout=10.0)
finally:
    drone.close()