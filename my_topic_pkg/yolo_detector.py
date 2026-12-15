import rclpy
import cv2
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from ultralytics import YOLO

class Yolo_detector(Node):
    def __init__(self):
        super().__init__('yolo_detector')
        #ROSメッセージとOpenCV画像を変換するインスタンス作成「
        self.bridge = CvBridge()
        #YOLOモデル読み込む
        self.model = YOLO('yolo11n.pt')
        self.sub = self.create_subscription(Image, '/camera/image_raw',self.image_callback, 10)

    def image_callback(self, msg):
        #ImageメッセージをBGR画像に変換
        cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        #YOLOで物体検出
        result = self.model(cv_image, verbose=False)
        #検出した物体の枠とラベルを画像に描画
        annotated_frame = result[0].plot()
        #リアルタイム表示
        cv2.imshow('YOLO Detection', annotated_frame)
        cv2.waitKey(1)



def main():
    rclpy.init()
    node = Yolo_detector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.try_shutdown()

if __name__ == '__main__':
    main()
