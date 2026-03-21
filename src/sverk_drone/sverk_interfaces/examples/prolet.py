import time
import sverk_interfaces


def print_telemetry(drone, frame_id="map"):
    try:
        t = drone.controll.get_telemetry(frame_id=frame_id)
        print(
            f"connected={t.connected} armed={t.armed} mode={t.mode} "
            f"pos=({t.x:.2f}, {t.y:.2f}, {t.z:.2f}) yaw={t.yaw:.2f} "
            f"vel=({t.vx:.2f}, {t.vy:.2f}, {t.vz:.2f}) "
            f"lat={t.lat:.6f} lon={t.lon:.6f} alt={t.alt:.2f}"
        )
    except Exception as e:
        print(f"telemetry error: {e}")


def sleep_with_telemetry(drone, duration, period=0.5, frame_id="map"):
    end_time = time.monotonic() + duration
    while time.monotonic() < end_time:
        print_telemetry(drone, frame_id=frame_id)
        remaining = end_time - time.monotonic()
        time.sleep(min(period, max(0.0, remaining)))


drone = sverk_interfaces.init(Nodename="example_simple_takeoff_land_with_telemetry")

try:
    # 1. Takeoff to 0.75 m relative to body (frame_id='body'), with auto-arm.
    drone.controll.navigate(
        x=0.0,
        y=0.0,
        z=0.75,
        yaw=0.0,
        speed=0.35,
        frame_id="body",
        auto_arm=True
    )

    print("Takeoff...")
    sleep_with_telemetry(drone, duration=10.0, period=0.5, frame_id="map")

    # 2. Fly 1 m forward in body frame (body X axis).
    drone.controll.navigate(
        x=1.0,
        y=0.0,
        z=0.0,
        yaw=0.0,
        speed=0.35,
        frame_id="body",
        auto_arm=False
    )

    print("Forward...")
    sleep_with_telemetry(drone, duration=5.0, period=0.5, frame_id="map")

    # 3. Land.
    print("Landing...")
    land_resp = drone.controll.land(timeout=10.0)
    print("land:", land_resp.success, land_resp.message)

    # Ещё немного печати во время посадки
    sleep_with_telemetry(drone, duration=3.0, period=0.5, frame_id="map")

finally:
    drone.close()