import rclpy
import math
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry

class MoveDistanceNode(Node):
    def __init__(self):
        super().__init__('move_distance_node')
        self.start_x = None
        self.start_y = None
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.sub = self.create_subscription(Odometry, '/odom', self.callback, 10)
    def callback(self, msg):
        twist = TwistStamped()
        twist.header.stamp = self.get_clock().now().to_msg()
        current_x = msg.pose.pose.position.x
        current_y = msg.pose.pose.position.y
        if self.start_x is None:
            self.start_x = current_x
        if self.start_y is None:    
            self.start_y = current_y
        distance = math.hypot(current_x - self.start_x, current_y - self.start_y)    
        if distance < 1.0:
            twist.twist.linear.x = 0.2
        else:
            twist.twist.linear.x = 0.0
            self.get_logger().info(f'目標到達:{distance:.2f}m')
        self.pub.publish(twist)

def main():
    rclpy.init()
    node = MoveDistanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()