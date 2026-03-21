"""
Простой пример: взлёт, пролёт 1 м вперёд по body, посадка.
"""

import time
import sverk_interfaces

drone = sverk_interfaces.init(Nodename="example_simple_takeoff_land")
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

    # 2. Пролёт 1 м вперёд по корпусу (ось X body).
    drone.controll.navigate(
        x=1.0,
        y=0.0,
        z=0.0,
        yaw=0.0,
        speed=0.5,
        frame_id="body",
        auto_arm=False
    )

    # Небольшая пауза в воздухе.
    time.sleep(5.0)

    # 3. Посадка.
    land_resp = drone.controll.land(timeout=10.0)
    print("land:", land_resp.success, land_resp.message)
finally:
    drone.close()

