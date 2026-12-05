import rclpy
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
        front_dist = msg.ranges[0]
        if front_dist < 0.5:
            twist.twist.linear.x = 0.0
        else:
            twist.twist.linear.x = 0.2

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
