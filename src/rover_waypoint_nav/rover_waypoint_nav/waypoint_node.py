import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
import math

class WaypointNavigator(Node):
    """
    ROS 2 Node that navigates a diff-drive rover through an array of waypoints.
    It leverages a proportional controller evaluating odometry feedback.
    """
    def __init__(self):
        super().__init__('waypoint_navigator')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        
        self.declare_parameter('waypoints_x', [2.0, 2.0, 0.0, 0.0])
        self.declare_parameter('waypoints_y', [0.0, -2.0, -2.0, 0.0])
        
        wx = self.get_parameter('waypoints_x').value
        wy = self.get_parameter('waypoints_y').value
        
        if len(wx) != len(wy):
            self.get_logger().error("Waypoints X and Y lists must be of equal length.")
            self.waypoints = []
        else:
            self.waypoints = list(zip(wx, wy))
            self.get_logger().info(f"Loaded waypoints: {self.waypoints}")

        self.current_wp_index = 0
        
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.has_odom = False
        
        self.timer = self.create_timer(0.1, self.control_loop)
        
    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        orientation_q = msg.pose.pose.orientation
        
        # Convert quaternion to euler angles to extract yaw
        siny_cosp = 2 * (orientation_q.w * orientation_q.z + orientation_q.x * orientation_q.y)
        cosy_cosp = 1 - 2 * (orientation_q.y * orientation_q.y + orientation_q.z * orientation_q.z)
        self.yaw = math.atan2(siny_cosp, cosy_cosp)
        self.has_odom = True
        
    def control_loop(self):
        if not self.has_odom:
            return

        # Check if we have completed the full trajectory
        if self.current_wp_index >= len(self.waypoints):
            msg = Twist()
            self.cmd_pub.publish(msg)
            self.get_logger().info('Finished trajectory!')
            rclpy.shutdown()
            return
            
        target_x, target_y = self.waypoints[self.current_wp_index]
        dx = target_x - self.x
        dy = target_y - self.y
        distance = math.sqrt(dx**2 + dy**2)
        angle_to_target = math.atan2(dy, dx)
        
        # Normalize the angle difference between -pi and pi
        angle_diff = angle_to_target - self.yaw
        while angle_diff > math.pi:
            angle_diff -= 2 * math.pi
        while angle_diff < -math.pi:
            angle_diff += 2 * math.pi
            
        msg = Twist()
        
        # State transitions
        if distance < 0.2:
            self.get_logger().info(f'Reached waypoint {self.current_wp_index}: ({target_x}, {target_y})')
            self.current_wp_index += 1
        else:
            # Point-and-shoot logic state machine
            if abs(angle_diff) > 0.15:
                # Isolate heading error and turn in place
                msg.angular.z = 0.8 * angle_diff
            else:
                # Drive forward proportional to distance while keeping heading stable
                msg.linear.x = min(0.6, distance * 0.5)
                msg.angular.z = 0.8 * angle_diff
                
        self.cmd_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = WaypointNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except rclpy.executors.ExternalShutdownException:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()

if __name__ == '__main__':
    main()
