import rclpy
import math
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry

class TurnNode(Node):
    def __init__(self):
        super().__init__('turn_angle')
        self.start_yaw = None
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.sub = self.create_subscription(Odometry, '/odom', self.callback, 10)
   
   
    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle
    
    def callback(self,msg):
        twist = TwistStamped()
        twist.header.stamp = self.get_clock().now().to_msg()
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        current_yaw = math.atan2(siny_cosp, cosy_cosp)
        if self.start_yaw is None:
            self.start_yaw = current_yaw

        diff = self.normalize_angle(current_yaw - self.start_yaw)
        if diff < math.radians(90):
            twist.twist.angular.z = 0.5
        else:
            twist.twist.angular.z = 0.0
            self.get_logger().info(f'目標到達:{math.degrees(diff):.2f}度')
        self.pub.publish(twist)

def main():
    rclpy.init()
    node = TurnNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    
if __name__ == '__main__':
     main()