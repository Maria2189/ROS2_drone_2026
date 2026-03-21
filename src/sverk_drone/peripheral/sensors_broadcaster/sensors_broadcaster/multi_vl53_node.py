import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import board
import busio
from digitalio import DigitalInOut, Direction
from adafruit_vl53l1x import VL53L1X
import time

class MultiVL53Publisher(Node):
    def __init__(self):
        super().__init__('multi_vl53_node')

        # 1. Декларируем параметр (по умолчанию 3 пина)
        self.declare_parameter('xshut_pins', [4, 17, 27])
        
        # Получаем значения параметров
        pin_numbers = self.get_parameter('xshut_pins').get_parameter_value().integer_array_value
        self.get_logger().info(f'Инициализация для пинов: {pin_numbers}')

        # 2. Инициализация I2C
        try:
            self.i2c = busio.I2C(board.SCL, board.SDA)
            self.get_logger().info('I2C шина инициализирована')
        except Exception as e:
            self.get_logger().error(f'Ошибка I2C: {e}')
            return

        self.sensors = []
        self.pubs = []

        # 3. Динамическое создание паблишеров
        for i in range(len(pin_numbers)):
            topic = f'sensor_{i+1}/range'
            self.pubs.append(self.create_publisher(Float32, topic, 10))

        # 4. Инициализация датчиков
        self.init_sensors(pin_numbers)

        # 5. Таймер опроса (20 Гц)
        if self.sensors:
            self.timer = self.create_timer(0.05, self.timer_callback)

    def init_sensors(self, pin_numbers):
        xshuts = []
        
        # Подготовка XSHUT пинов
        for pin_num in pin_numbers:
            try:
                # Превращаем число (например, 4) в board.D4
                pin_name = f'D{pin_num}'
                board_pin = getattr(board, pin_name)
                
                x_pin = DigitalInOut(board_pin)
                x_pin.direction = Direction.OUTPUT
                x_pin.value = False
                xshuts.append(x_pin)
            except AttributeError:
                self.get_logger().error(f'Пин {pin_num} не найден на плате!')

        time.sleep(0.5)  # Короткая пауза для сброса

        # Базовый адрес 0x29 (стандарт VL53), будем менять на 0x30, 0x31...
        base_address = 0x30

        for i, x_pin in enumerate(xshuts):
            x_pin.value = True
            time.sleep(0.1) # Даем датчику проснуться

            try:
                new_addr = base_address + i
                vl = VL53L1X(self.i2c)
                vl.set_address(new_addr)
                
                vl.distance_mode = 2  # Long range
                vl.timing_budget = 50
                vl.start_ranging()

                self.sensors.append(vl)
                self.get_logger().info(f'Датчик {i+1} готов: пин XSHUT={pin_numbers[i]}, адрес={hex(new_addr)}')
            except Exception as e:
                self.get_logger().error(f'Не удалось запустить датчик на пине {pin_numbers[i]}: {e}')
                x_pin.value = False

    def timer_callback(self):
        for i, sensor in enumerate(self.sensors):
            try:
                if sensor.data_ready:
                    curr_dist = sensor.distance
                    if curr_dist is not None:
                        msg = Float32()
                        # Перевод из см в метры
                        msg.data = float(curr_dist / 100.0)
                        self.pubs[i].publish(msg)
                    sensor.clear_interrupt()
            except Exception as e:
                self.get_logger().warn(f'Ошибка чтения датчика {i+1}: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = MultiVL53Publisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Выключение ноды...')
    finally:
        for sensor in node.sensors:
            try:
                sensor.stop_ranging()
            except:
                pass
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
