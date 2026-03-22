import time
import sverk_interfaces

ALTITUDE = 1.0
SPEED = 0.4
TOLERANCE = 0.20
TIMEOUT = 40.0
PAUSE_BETWEEN_POINTS = 1.0

MARKERS = {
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

ROUTE = [64, 1, 7, 60, 51, 62, 81, 61, 50]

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

drone = sverk_interfaces.init(Nodename="aruco_marker_route_demo")

try:
    start = drone.controll.get_telemetry(frame_id="map")
    yaw = start.yaw

    x0, y0 = MARKERS[64]
    print(f"Takeoff above marker 64 -> ({x0:.2f}, {y0:.2f}, {ALTITUDE:.2f})")

    drone.controll.navigate_wait(
        x=x0,
        y=y0,
        z=ALTITUDE,
        yaw=yaw,
        speed=SPEED,
        frame_id="map",
        auto_arm=True,
        tolerance=TOLERANCE,
        timeout=TIMEOUT,
    )
    print_telemetry(drone, note="[after takeoff]")

    for marker_id in ROUTE:
        x, y = MARKERS[marker_id]
        print(f"Target marker {marker_id}: ({x:.2f}, {y:.2f}, {ALTITUDE:.2f})")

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

        print_telemetry(drone, note=f"[arrived at marker {marker_id}]")
        time.sleep(PAUSE_BETWEEN_POINTS)

    x0, y0 = MARKERS[64]
    print(f"Return to marker 64: ({x0:.2f}, {y0:.2f}, {ALTITUDE:.2f})")

    drone.controll.navigate_wait(
        x=x0,
        y=y0,
        z=ALTITUDE,
        yaw=yaw,
        speed=SPEED,
        frame_id="map",
        auto_arm=False,
        tolerance=TOLERANCE,
        timeout=TIMEOUT,
    )

    print_telemetry(drone, note="[before landing]")
    land_resp = drone.controll.land(timeout=10.0)
    print("land:", land_resp.success, land_resp.message)

finally:
    drone.close()
