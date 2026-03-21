"""
Пример: полёт по «кубу» в системе координат корпуса (body).

Фигура:
- взлёт вверх;
- квадрат вперёд/вправо/назад/влево по body;
- подъём ещё на один уровень и повтор квадрата (вторая «полка» куба);
- возвращение в исходную точку по body и посадка.
"""

import time
import sverk_interfaces

side = 1.0   # длина стороны квадрата, м
level = 1.0  # высота одного "этажа", м

drone = sverk_interfaces.init(Nodename="example_cube_mission")
try:
    # 1. Взлёт на первый уровень высоты относительно корпуса.
    drone.controll.navigate(
        x=0.0,
        y=0.0,
        z=level,
        yaw=0.0,
        speed=0.5,
        frame_id="body",
        auto_arm=True
    )
    time.sleep(5.0)

    # 2. Квадрат на первом уровне (вперёд, вправо, назад, влево).
    first_level_segments = [
        (side, 0.0, level),   # вперёд
        (0.0, -side, level),  # вправо (Y<0 в body)
        (-side, 0.0, level),  # назад
        (0.0, side, level),   # влево
    ]
    for dx, dy, dz in first_level_segments:
        drone.controll.navigate_wait(
            x=dx,
            y=dy,
            z=dz,
            yaw=0.0,
            speed=0.5,
            frame_id="map",
            auto_arm=False,
            tolerance=0.25,
            timeout=60.0,
        )
        time.sleep(0.5)

    # 3. Подъём на второй уровень высоты.
    drone.controll.navigate_wait(
        x=0.0,
        y=0.0,
        z=level*2,
        yaw=0.0,
        speed=0.5,
        frame_id="map",
        auto_arm=False,
        tolerance=0.25,
        timeout=60.0,
    )

    # 4. Квадрат на втором уровне.
    for dx, dy, dz in first_level_segments:
        drone.controll.navigate_wait(
            x=dx,
            y=dy,
            z=dz*2,
            yaw=0.0,
            speed=0.5,
            frame_id="map",
            auto_arm=False,
            tolerance=0.25,
            timeout=60.0,
        )
        time.sleep(0.5)

    # 5. Возврат на исходную высоту (опустить на level вниз).
    drone.controll.navigate_wait(
        x=0.0,
        y=0.0,
        z=level,
        yaw=0.0,
        speed=0.5,
        frame_id="map",
        auto_arm=False,
        tolerance=0.25,
        timeout=60.0,
    )

    # Небольшая пауза и посадка.
    time.sleep(2.0)
    drone.controll.land(timeout=10.0)
finally:
    drone.close()