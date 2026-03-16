import time
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.clock import Clock
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry


class MoveTurnKeepForward(Node):
   def __init__(self):
       super().__init__('move_turn_node')
      
       qos_profile_r = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=10)
       qos_profile_b = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=10)
      
       self.publisher = self.create_publisher(TwistStamped, '/cmd_vel', qos_profile_r)
       self.subscription = self.create_subscription(Odometry, '/odom', self.odom_callback, qos_profile_b)
      
       # Movement & Rotation Parameters
       self.target_distance = 1.0     
       self.linear_speed = 0.10          
       self.target_angle = math.pi / 2.0  # 90 degrees in radians
       self.angular_speed = 0.5     
       self.target_x = 1.0
       self.target_y = 1.0


       self.state = 'MOVE_TO_TARGET' #starting state
      
       # Tracking Translation
       self.start_x = None
       self.start_y = None
      
       # Tracking Rotation
       self.initial_yaw = None
       self.previous_yaw = 0.0
       
       self.accumulated_angle = 0.0
    def euler_from_quaternion(self, q):
       """Converts quaternion to Euler yaw angle."""
       siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
       cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
       return math.atan2(siny_cosp, cosy_cosp)
  
   import math


   #unnecesary
   def euler_from_quaternion_v2(x, y, z, w):
       """
       Convert a quaternion into euler angles (roll, pitch, yaw)
       roll is rotation around x in radians (counterclockwise)
       pitch is rotation around y in radians (counterclockwise)
       yaw is rotation around z in radians (counterclockwise)
       """
       t0 = +2.0 * (w * x + y * z)
       t1 = +1.0 - 2.0 * (x * x + y * y)
       roll_x = math.atan2(t0, t1)
      
       t2 = +2.0 * (w * y - z * x)
       t2 = +1.0 if t2 > +1.0 else t2
       t2 = -1.0 if t2 < -1.0 else t2
       pitch_y = math.asin(t2)
      
       t3 = +2.0 * (w * z + x * y)
       t4 = +1.0 - 2.0 * (y * y + z * z)
       yaw_z = math.atan2(t3, t4)
      
       return yaw_z # We only need yaw for a 2D robot like TurtleBot


   def get_angle_to_turn(current_x, current_y, current_yaw, target_x, target_y):
       """
       Calculates the shortest turning angle required to face a target point.
       Returns the angle in radians. Positive = turn left, Negative = turn right.
       """
       # 1. Calculate the global angle to the target point
       target_yaw = math.atan2(target_y - current_y, target_x - current_x)
      
       # 2. Calculate the difference
       angle_diff = target_yaw - current_yaw
      
       # 3. Normalize the angle to the range [-pi, pi]
       # Using math.atan2(sin, cos) is a clever trick to instantly normalize angles
       angle_to_turn = math.atan2(math.sin(angle_diff), math.cos(angle_diff))
      
       return angle_to_turn


   def odom_callback(self, msg):
       #optimise
       move_msg = TwistStamped()
       move_msg.header.stamp = Clock().now().to_msg()
       move_msg.header.frame_id = ''
       move_msg.twist.linear.x = 0.0
       move_msg.twist.linear.y = 0.0
       move_msg.twist.linear.z = 0.0
       move_msg.twist.angular.x = 0.0
       move_msg.twist.angular.y = 0.0
       move_msg.twist.angular.z = 0.0


       current_x = msg.pose.pose.position.x
       current_y = msg.pose.pose.position.y
       current_z = msg.pose.pose.position.z
       self.get_logger().info('MOVING TO TARGET...')
       current_yaw = self.euler_from_quaternion(msg.pose.pose.orientation)
      
       if self.state == 'MOVE_TO_TARGET':
           # if self.start_x is None and self.start_y is None:
           #     self.start_x = current_x
           #     self.start_y = current_y
           #     self.get_logger().info('MOVING FORWARD...')
           #     return


           self.get_logger().info(f'current x and z: {current_x} { current_y} {current_z}')
           #move_msg.twist.linear.x = self.linear_speed
          


       self.publisher.publish(move_msg)


def main(args=None):
   rclpy.init(args=args)
   node = MoveTurnKeepForward()
  
   try:
       rclpy.spin(node)
   except KeyboardInterrupt:
       node.get_logger().info('Interrupted by user. Stopping.')
   finally:
       stop_msg = TwistStamped()
       stop_msg.header.stamp = Clock().now().to_msg()
       stop_msg.header.frame_id = ''
       node.publisher.publish(stop_msg)
       node.destroy_node()
       rclpy.shutdown()


if __name__ == '__main__':
   main()
