"""
Примеры работы с fmu_calibration_control через drone.fcu:
- обычный дизарм;
- принудительный дизарм;
- Kill Switch;
- калибровки датчиков.

ВНИМАНИЕ: force_disarm и kill_switch немедленно снимают ARM / останавливают моторы.
Использовать только в безопасных условиях.
"""

import time
import sverk_interfaces

drone = sverk_interfaces.init(Nodename="example_safety_and_calibration")
try:
    print("Обычный дизарм (если дрон на земле)...")
    resp = drone.fcu.disarm()
    print("disarm:", resp.success, resp.message)

    time.sleep(2.0)

    print("Принудительный дизарм (force_disarm)...")
    resp = drone.fcu.force_disarm()
    print("force_disarm:", resp.success, resp.message)

    # Пример калибровок (должен быть pre-arm, дрон не в полёте).
    print("Калибровка гироскопа...")
    drone.fcu.calibrate_gyro()
    time.sleep(1.0)

    print("Калибровка акселерометра...")
    drone.fcu.calibrate_accel()
    time.sleep(1.0)

    print("Калибровка уровня горизонта...")
    drone.fcu.calibrate_level()
    time.sleep(1.0)

    print("При необходимости можно вызвать Kill Switch:")
    print("drone.fcu.kill_switch()  # ОСТОРОЖНО: мгновенная остановка моторов")
finally:
    drone.close()
