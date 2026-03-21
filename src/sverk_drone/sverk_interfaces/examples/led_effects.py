"""
Пример работы со светодиодной лентой через drone.led: эффекты и цвет.

Требуется запущенная нода led_control (ros2 launch led_control led.launch.py)
и пакет led_interfaces в workspace.

Эффекты: fill, blink, blink_fast, fade, wipe, flash, rainbow, rainbow_fill.
"""

import time
import sverk_interfaces

drone = sverk_interfaces.init(Nodename="example_led_effects")
try:
    if not drone.led:
        print("LED API недоступен: установите led_interfaces и запустите led_control.")
        exit(1)

    print("Заливка красным (fill)...")
    drone.led.set_effect("fill", r=255, g=0, b=0)
    time.sleep(2.0)

    print("Плавный переход к зелёному (fade)...")
    drone.led.set_effect("fade", r=0, g=255, b=0)
    time.sleep(2.0)

    print("Мигание синим (blink)...")
    drone.led.set_effect("blink", r=0, g=0, b=255)
    time.sleep(3.0)

    print("Радуга (rainbow)...")
    drone.led.set_effect("rainbow", r=0, g=0, b=0)
    time.sleep(4.0)

    print("Быстрое мигание (blink_fast) оранжевым...")
    drone.led.set_effect("blink_fast", r=255, g=165, b=0)
    time.sleep(3.0)

    print("Возврат к заливке белым (fill)...")
    drone.led.set_effect("fill", r=255, g=255, b=255)
    time.sleep(1.0)

    print("Готово.")
finally:
    drone.close()
