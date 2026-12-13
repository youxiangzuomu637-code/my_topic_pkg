import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException

class TfListenerNode(Node):
    def __init__(self):
        super().__init__('tf_listener_node')

        #Buffer(データの貯蔵庫)・transformListener(受信機)の初期化
        self.tf_buffer = Buffer()
        self.tf_transformlistener = TransformListener(self.tf_buffer, self)

        #1秒ごとのタイマー作成
        self.timer = self.create_timer(1.0, self.timer_callback)

    def timer_callback(self):
        try:
            #mapから見たbase_linkの最新位置取得
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time())

            #座標を取り出して出力
            x = t.transform.translation.x
            y = t.transform.translation.y

            self.get_logger().info(f'現在地: x={x:.2f} y={y:.2f}')

        except TransformException as ex:
            self.get_logger().warn(f'TF待機中: {ex}')

def main():
    rclpy.init()
    node = TfListenerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

