import rclpy
import math
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

class SafeSquareMoveNode(Node):
    def __init__(self):
        super().__init__('safe_square_move')
        self.state = 'MOVE'
        self.side_count = 0
        self.start_x = None
        self.start_y = None
        self.state_yaw = None
        self.is_obstancle = False
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.sub = self.create_subscription(Odometry, '/odom', self.callback, 10)
        self.scan_sub = self.create_subscription(LaserScan,'/scan',self.scan_callback,10)


    
    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle


    def scan_callback(self,msg):
        front_ranges = msg.ranges[0:16] + msg.ranges[345:360]
        valid_ranges = [r for r in front_ranges if msg.range_min < r < msg.range_max]
        if valid_ranges and min(valid_ranges) < 0.5:
            self.is_obstancle = True
        else:
            self.is_obstancle = False
    
    
    def callback(self, msg):
        twist = TwistStamped()
        twist.header.stamp = self.get_clock().now().to_msg()
       
        if self.state == 'MOVE':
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
                self.state = 'TURN'
                self.state_yaw = None
        
        elif self.state == 'TURN':
            q = msg.pose.pose.orientation
            siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            current_yaw = math.atan2(siny_cosp, cosy_cosp)
            if self.state_yaw is None:
                self.state_yaw = current_yaw
            diff = self.normalize_angle(current_yaw - self.state_yaw)    
            if diff < math.radians(90):
                twist.twist.angular.z = 0.5
            else:
                twist.twist.angular.z = 0.0
                self.side_count += 1
                if self.side_count < 4:
                    self.state = 'MOVE'
                    self.start_x = None
                    self.start_y = None
                else:
                    self.state = 'DONE'
                    self.get_logger().info('スクエア走行完了')
            
        elif self.state == 'DONE':
            twist.twist.linear.x = 0.0
            twist.twist.angular.z = 0.0


        if self.is_obstancle == True:
            twist.twist.linear.x = 0.0
            twist.twist.angular.z = 0.0
            
        self.pub.publish(twist)

def main():
    rclpy.init()
    node =SafeSquareMoveNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
