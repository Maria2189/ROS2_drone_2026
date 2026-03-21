"""
Пример низкоуровневого управления светодиодами: задание цвета по индексу
и чтение состояния ленты из топика /led/state.

Требуется запущенная нода led_control (ros2 launch led_control led.launch.py)
и пакет led_interfaces в workspace.
"""

import time
import sverk_interfaces

drone = sverk_interfaces.init(Nodename="example_led_set_leds")
try:
    if not drone.led:
        print("LED API недоступен: установите led_interfaces и запустите led_control.")
        exit(1)

    # Вариант 1: список кортежей (index, r, g, b)
    print("Устанавливаем первые 5 светодиодов: красный, зелёный, синий, жёлтый, белый...")
    drone.led.set_leds([
        (0, 255, 0, 0),
        (1, 0, 255, 0),
        (2, 0, 0, 255),
        (3, 255, 255, 0),
        (4, 255, 255, 255),
    ])
    time.sleep(2.0)

    # Вариант 2: список словарей
    print("Меняем цвета по индексам через словари...")
    drone.led.set_leds([
        {"index": 0, "r": 255, "g": 100, "b": 100},
        {"index": 1, "r": 100, "g": 255, "b": 100},
        {"index": 2, "r": 100, "g": 100, "b": 255},
    ])
    time.sleep(2.0)

    # Чтение текущего состояния ленты из топика /led/state
    print("Читаем состояние ленты (один раз из /led/state)...")
    state = drone.led.get_state(timeout=3.0)
    if state:
        print(f"  Всего светодиодов: {len(state.leds)}")
        for i, led in enumerate(state.leds[:5]):
            print(f"  LED[{led.index}] R={led.r} G={led.g} B={led.b}")
    else:
        print("  Таймаут: сообщение не получено.")

    # Возврат к эффекту (заливка) — после set_leds нода снова может показывать эффекты
    print("Включаем эффект заливки синим...")
    drone.led.set_effect("fill", r=0, g=0, b=255)
    time.sleep(1.0)

    print("Готово.")
finally:
    drone.close()
