import time
import sverk_interfaces

ALTITUDE = 0.5
SPEED = 0.15
TOLERANCE = 0.15
TIMEOUT = 60.0
PAUSE = 1.0

# Правильная карта меток из markers.txt
MARKERS = {
    7:  (0.00, 0.00),
    1:  (0.80, 0.00),
    64: (1.60, 0.00),

    60: (0.00, 0.80),
    51: (0.80, 0.80),
    62: (1.60, 0.80),

    50: (0.00, 1.60),
    61: (0.80, 1.60),
    81: (1.60, 1.60),
}

# Жёстко зашитый безопасный маршрут с учётом двух стенок
ROUTE = [64, 62, 81, 61, 51, 1, 7, 60, 50]


def print_telemetry(drone, note=""):
    t = drone.controll.get_telemetry(frame_id="map")
    print(
        f"{note} "
        f"mode={t.mode} armed={t.armed} "
        f"pos=({t.x:.2f}, {t.y:.2f}, {t.z:.2f}) "
        f"yaw={t.yaw:.2f} "
        f"vel=({t.vx:.2f}, {t.vy:.2f}, {t.vz:.2f})"
    )
    return t


drone = sverk_interfaces.init(Nodename="aruco_route_hardcoded")

try:
    # Текущий yaw сохраняем, чтобы дрон не дёргал курс без необходимости
    start = drone.controll.get_telemetry(frame_id="map")
    yaw = start.yaw

    # Взлёт на месте
    print("[takeoff] vertical takeoff")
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
    print_telemetry(drone, note="[after takeoff]")

    # Полёт по безопасному маршруту
    for marker_id in ROUTE:
        x, y = MARKERS[marker_id]
        print(f"[go] marker {marker_id} -> ({x:.2f}, {y:.2f}, {ALTITUDE:.2f})")

        drone.controll.navigate_wait(
            x=x,
            y=y,
            z=ALTITUDE,
            yaw=yaw,
            speed=SPEED,
            frame_id="map",
            auto_arm=False,
            tolerance=TOLERANCE,
            timeout=TIMEOUT,
        )

        print_telemetry(drone, note=f"[arrived {marker_id}]")
        time.sleep(PAUSE)

    # Посадка в последней точке
    print("[landing] landing at final marker")
    land_resp = drone.controll.land(timeout=10.0)
    print("land:", land_resp.success, land_resp.message)

finally:
    drone.close()