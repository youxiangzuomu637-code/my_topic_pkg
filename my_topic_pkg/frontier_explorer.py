import rclpy
import random
import math
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException
from action_msgs.msg import GoalStatus

class FrontierExplorerNode(Node):
    def __init__(self):
        super().__init__('frontier_explorer')
        self.sub = self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)
        self.is_navigating = False
        self.map_data = None
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tried_goals = []
        self.current_goal = None
        self.timer = self.create_timer(2.0, self.export_loop)

    def get_robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time())
            x = t.transform.translation.x
            y = t.transform.translation.y
            return x, y
        except TransformException as ex:
            self.get_logger().warn(f'TF待機中: {ex}')
            return None

    def export_loop(self):
        if self.map_data == None or self.is_navigating == True :
            return
        if  not self.nav_client.wait_for_server(timeout_sec = 1.0):
            return
        frontiers = self.find_safe_frontier(self.map_data)    
        if not frontiers:
            self.get_logger().info('マッピング完了!')
            return

        #現在地を取得して一番近いフロンティアを選ぶ
        pose = self.get_robot_pose()
        if pose is None:
            goal_x, goal_y = random.choice(frontiers)
        else:
            rx, ry = pose
            # 1. すでに試したゴールの近く(0.4m以内)を除外する
            untried_frontiers = [
                p for p in frontiers
                if all(math.hypot(p[0] - tx, p[1] - ty) >= 0.4 for tx, ty in self.tried_goals)
            ]

            # もし全部試してしまっていたら履歴をリセット
            if not untried_frontiers:
                self.tried_goals.clear()
                untried_frontiers = frontiers

            # 2. 現在地から 0.5m 以上離れた候補に絞る
            far_frontiers = [
                p for p in untried_frontiers
                if math.hypot(p[0] - rx, p[1] - ry) >= 0.5
            ]
            candidates = far_frontiers if far_frontiers else untried_frontiers

            goal_x, goal_y = min(
                candidates,
                key=lambda p: math.hypot(p[0] - rx, p[1] - ry)
            )
        self.current_goal = (goal_x, goal_y)
        self.send_goal(goal_x, goal_y)

    def send_goal(self, x, y):
            goal_msg = NavigateToPose.Goal()
            goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
            goal_msg.pose.header.frame_id = 'map'
            goal_msg.pose.pose.position.x = x
            goal_msg.pose.pose.position.y = y
            goal_msg.pose.pose.orientation.w = 1.0

            self.get_logger().info(f'ゴール送信: x={x:.2f}, y={y:.2f}')
            self.is_navigating = True

            future = self.nav_client.send_goal_async(goal_msg)
            future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('ゴールが拒否されました。別の候補を探します')
            self.is_navigating = False
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('ゴールに到達しました!次の探索に移ります')
        else:
            self.get_logger().warn(f'到達できませんでした (status={status})。この地点をスキップします')

        if self.current_goal is not None:
            self.tried_goals.append(self.current_goal)

        self.is_navigating = False

    def find_safe_frontier(self, msg):
        width = msg.info.width
        height = msg.info.height
        margin = 4 #周囲の壁チェック時に地図の外へはみ出さないための余白
        frontiers = [] #見つけた(wx, wy)を入れるリスト

        for y in range (margin, height - margin):
            for x in range(margin, width - margin):
                idx = y * msg.info.width + x
                value = msg.data[idx]
                neighbors = [
                    msg.data[(y + 1) * width + x],
                    msg.data[(y - 1) * width + x],
                    msg.data[y * width + (x + 1)],
                    msg.data[y * width + (x - 1)],
                ]

                if value != 0: 
                    continue
                if -1 not in neighbors:
                    continue
                near_wall = False
                for dy in range(-margin, margin + 1):
                    for dx in range(-margin, margin + 1):
                        check_idx = (y + dy) * width + (x + dx)
                        if msg.data[check_idx] > 50:
                            near_wall = True
                            break
                    if near_wall:
                        break     
                if near_wall:
                    continue
                res = msg.info.resolution          # 1マスあたりのメートル（通常 0.05）
                origin_x = msg.info.origin.position.x  # 地図の左端の X 座標
                origin_y = msg.info.origin.position.y  # 地図の下端の Y 座標

                # マスの中心座標（メートル）に変換
                wx = origin_x + (x + 0.5) * res
                wy = origin_y + (y + 0.5) * res
                frontiers.append((wx, wy))
        return frontiers    
    
    
    def map_callback(self, msg):
        self.map_data = msg 

def main():
    rclpy.init()
    node = FrontierExplorerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
