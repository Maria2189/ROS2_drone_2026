"""
Простой пример: взлёт, пролёт 1 м вперёд по body, посадка.
"""

import time
import sverk_interfaces


def main():
    drone = sverk_interfaces.init(Nodename="example_simple_takeoff_land")
    try:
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

        drone.controll.navigate(
            x=1.0,
            y=0.0,
            z=0.0,
            yaw=0.0,
            speed=0.5,
            frame_id="body",
            auto_arm=False
        )

        time.sleep(5.0)

        land_resp = drone.controll.land(timeout=10.0)
        print("land:", land_resp.success, land_resp.message)
    finally:
        drone.close()


if __name__ == "__main__":
    main()

