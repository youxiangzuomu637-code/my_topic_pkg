import rclpy
import math
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped

class SafetyStopNode(Node):
    def __init__(self):
        super().__init__('safety_stop_node')
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.sub = self.create_subscription(LaserScan, '/scan', self.callback, 10)

    def callback(self,msg):
        twist = TwistStamped()
        twist.header.stamp = self.get_clock().now().to_msg()
        valid_ranges = []
        front_dist = msg.ranges[0:16] + msg.ranges[-15:]
        for i in front_dist:
            if math.isfinite(i) and i > 0.0:
                valid_ranges.append(i)

        min_dist = float('inf')
        if len(valid_ranges) > 0:
            min_dist = min(valid_ranges)
        if min_dist < 0.5:
            twist.twist.linear.x = 0.0
            twist.twist.angular.z = 0.5
        else:
            twist.twist.linear.x = 0.2
            twist.twist.angular.z = 0.0

        self.pub.publish(twist)

def main():
    rclpy.init()
    node = SafetyStopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
