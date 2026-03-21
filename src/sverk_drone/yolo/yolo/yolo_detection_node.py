import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
from ultralytics import YOLO # Стандартная библиотека для YOLOv8

class YoloNode(Node):
    def __init__(self):
        super().__init__('yolo_detection_node')
        # Подписываемся на топик камеры (проверьте имя через ros2 topic list)
        self.subscription = self.create_subscription(
            Image,
            '/camera/image_raw', 
            self.listener_callback,
            10)
        self.bridge = CvBridge()
        # Загружаем модель (v8n - самая легкая для бортового ПК)
        self.model = YOLO('yolov8n.pt') 
        self.get_logger().info('YOLOv8 нода запущена и готова к детекции')

    def listener_callback(self, data):
        # Конвертируем сообщение ROS в формат OpenCV
        current_frame = self.bridge.imgmsg_to_cv2(data, 'bgr8')
        
        # Запуск инференса (обработки)
        results = self.model(current_frame, conf=0.5, verbose=False)
        
        # Отрисовка результатов (для просмотра в RosBoard)
        annotated_frame = results[0].plot()
        
        # Здесь можно добавить логику реакции дрона на объекты
        for result in results[0].boxes:
            class_id = int(result.cls[0])
            name = self.model.names[class_id]
            self.get_logger().info(f'Обнаружен объект: {name}')

def main(args=None):
    rclpy.init(args=args)
    yolo_node = YoloNode()
    rclpy.spin(yolo_node)
    yolo_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()