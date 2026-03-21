"""
Пример: полёт по круговой траектории с помощью set_position.
"""

import math
import time
import sverk_interfaces

radius = 0.6   # радиус окружности, м
omega = 0.3    # угловая скорость, рад/с
duration = 20  # длительность движения по кругу, с

drone = sverk_interfaces.init(Nodename="example_circle_trajectory")
try:
    # 1. Взлёт на 1.5 м относительно корпуса (frame_id='body'), с автоармингом.
    drone.controll.navigate(
        x=0.0,
        y=0.0,
        z=1.5,
        yaw=0.0,
        speed=0.5,
        frame_id="body",
        auto_arm=True
    )
    time.sleep(10.0)

    # Стартовая точка и высота в map.
    start = drone.controll.get_telemetry(frame_id="map")

    # Взлёт / набор высоты.
    target_z = start.z, 1.0

    start_time = time.monotonic()
    rate = 10.0  # Гц
    dt = 1.0 / rate

    while time.monotonic() - start_time < duration:
        t = time.monotonic() - start_time
        angle = omega * t
        x = start.x + math.sin(angle) * radius
        y = start.y + math.cos(angle) * radius

        drone.controll.set_position(
            x=x,
            y=y,
            z=target_z,
            yaw=start.yaw,
            frame_id="map",
            auto_arm=False,
        )

        time.sleep(dt)

    # Возврат в стартовую точку и посадка.
    drone.controll.navigate(
        x=start.x,
        y=start.y,
        z=target_z,
        yaw=start.yaw,
        speed=0.5,
        frame_id="map",
        auto_arm=False,
    )
    time.sleep(5.0)
    drone.controll.land(timeout=10.0)
finally:
    drone.close()