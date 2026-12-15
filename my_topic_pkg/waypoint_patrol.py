import rclpy
import math
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def create_pose(navigator, x, y, yaw_deg):
    #(x, y)座標と向きからNav2用のPoseStampedデータを作成する
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    
    #目標座標をセット
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)

    ## 度数法(deg) → ラジアン(rad) → クォータニオン(z, w)へ変換
    yaw = math.radians(yaw_deg)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose

def main():
    rclpy.init()
    navigator = BasicNavigator()
    #初期位置をセットし、Nav2 がアクティブになるまで待機
    initial_pose = create_pose(navigator, -2.0, -0.5, 0.0)
    navigator.setInitialPose(initial_pose)
    navigator.waitUntilNav2Active()
    #巡回するウェイポイント（x, y, ゴール時の向き[度]）をリスト化
    waypoints = [
        create_pose(navigator, -0.5, -0.5, 0.0),
        create_pose(navigator, 0.5, 0.5, 0.0), 
        create_pose(navigator, 0.5, -0.5, 0.0)
        ]
    #複数地点の自動巡回を開始（命令だけ送ってすぐ次の行へ進む）
    navigator.followWaypoints(waypoints)
    #すべての地点を回りきるまでループで待機
    while not navigator.isTaskComplete():
        pass
    
    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        print('巡回完了')
    else:
        print(f'巡回失敗: {result}')
    rclpy.shutdown()

if __name__ == '__main__':
    main()

