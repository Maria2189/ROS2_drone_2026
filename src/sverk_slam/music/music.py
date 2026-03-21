import rclpy
from rclpy.node import Node
from px4_msgs.msg import TuneControl

class MotorMusicNode(Node):
    def __init__(self):
        super().__init__('motor_music_node')
        # Создаем издателя в топик управления звуком PX4
        self.publisher = self.create_publisher(TuneControl, '/fmu/in/tune_control', 10)
        
        # Таймер для однократного запуска через 1 секунду после старта
        self.timer = self.create_timer(1.0, self.play_music)
        self.get_logger().info('Нода "Музыка на моторах" запущена')

    def play_music(self):
        msg = TuneControl()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.tune_id = 0           # Custom tune
        msg.tune_override = True 
        
        # Замени msg.strength на msg.volume
        msg.volume = 40           # Громкость (0-100)
        
        # Сама мелодия
        # T110 (темп), L4 (длительность), O3 (октава)
        # Если в твоем образе TuneControl принимает строку, используй MML:
        # "MNT110 L4 O3 G G G E.8 B16 G E.8 B16 G2"
        
        self.publisher.publish(msg)
        self.get_logger().info('Команда отправлена!')
        self.timer.cancel()

def main(args=None):
    rclpy.init(args=args)
    node = MotorMusicNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()