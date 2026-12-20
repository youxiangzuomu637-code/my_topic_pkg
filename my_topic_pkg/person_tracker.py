import rclpy
import cv2
import math
import tf2_geometry_msgs
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from cv_bridge import CvBridge
from ultralytics import YOLO
from geometry_msgs.msg import PointStamped, PoseStamped
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time
from nav2_simple_commander.robot_navigator import BasicNavigator

class PersonTracker(Node):
    def __init__(self):
        super().__init__('person_tracker')
        #ROSメッセージとOpenCV画像を変換するインスタンス作成「
        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.goal_sent = False #毎フレーム連続送信するのを防ぐフラグ
        self.target_goal = None #送信待ちのゴールを一時保存する変数
        #YOLOモデル読み込む
        self.model = YOLO('yolo11n.pt')
        self.latest_scan = None
        self.sub = self.create_subscription(Image, '/camera/image_raw',self.image_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)

    def image_callback(self, msg):
        if self.latest_scan is None:
            return
        #ImageメッセージをBGR画像に変換
        cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        #YOLOで物体検出
        result = self.model(cv_image, verbose=False)
        #検出した物体の枠とラベルを画像に描画
        annotated_frame = result[0].plot()
        #処理中にデータ書き換わらないように,最新スキャンを固定
        scan = self.latest_scan
        #検出されたすべての物体を1つずつ確認
        for i in result[0].boxes:
            #クラスIDを取得し,モデル内の辞書から物体名に変換
            cls_id = int(i.cls[0])
            label = self.model.names[cls_id]
            if label == 'person':
                #バウンディングボックスの左上(x1,y1)と右下(x2,y2)のピクセル座標を取得
                x1, y1, x2, y2 = i.xyxy[0].tolist()
                #枠の横方向の中心ピクセル座標を計算
                u = (x1 + x2)/2.0
                #ピンホールカメラモデルで水平角度 theta [rad] を計算
                theta= math.atan2(320.0 - u, 530.47)
                angle_2pi = theta
                #負の角度には 2π を足して正の角度範囲に揃える
                if theta < 0:
                    angle_2pi = theta + 2.0 * math.pi
                # 角度から LiDAR の ranges 配列のインデックス番号を割り出す
                idx = int((angle_2pi - scan.angle_min)/scan.angle_increment)%len(scan.ranges)
                r = scan.ranges[idx]
                #LiDAR の有効測定範囲内（0.12m 〜 3.5m）ならログ出力
                if math.isfinite(r) and scan.range_min <= r <= scan.range_max:
                    self.get_logger().info(f'距離:{r:.2f}m,  角度:{math.degrees(theta):.1f}')
                    #人にぶつからないため0.7m手前を目標距離にする
                    dist = max(0.0, r - 0.7)
                    #base_scanの座標メッセージ作成
                    pt = PointStamped()
                    pt.header.frame_id = 'base_scan'
                    pt.header.stamp = Time().to_msg()
                    #距離と角度を前後・左右の直交座標に変換
                    pt.point.x = dist * math.cos(theta)
                    pt.point.y = dist * math.sin(theta)
                    pt.point.z = 0.0
                    #TF2を使ってbase_scan基準の座標をmap基準へ変換
                    try:
                        pt_map = self.tf_buffer.transform(pt, 'map')
                        map_x = pt_map.point.x
                        map_y = pt_map.point.y
                        self.get_logger().info(f'map座標 -> x:{map_x:.2f}, y:{map_y:.2f} ')
                        
                        #まだゴールを送っていなければNav2へ移動指令を1回だけ送信
                        if not self.goal_sent:
                            goal = PoseStamped()
                            goal.header.frame_id = 'map'
                            goal.header.stamp = Time().to_msg()
                            goal.pose.position.x = map_x
                            goal.pose.position.y = map_y
                            goal.pose.orientation.w = 1.0

                            self.goal_pub.publish(goal)
                            self.goal_sent = True
                            self.get_logger().info(f'/goal_pose 送信 -> x:{map_x:.2f}, y:{map_y:.2f}')
                    except Exception as e:
                        self.get_logger().warn(f'TF変換失敗: {e}')
        cv2.imshow('Person Tracker', annotated_frame)
        cv2.waitKey(1)

    def scan_callback(self, msg):
        #最新のLaserScanメッセージを保存
        self.latest_scan = msg

def main():
    rclpy.init()
    node = PersonTracker()
    try:
       rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.try_shutdown()



if __name__ == '__main__':
    main()

