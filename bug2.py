import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.clock import Clock
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


class MoveTurnKeepForward(Node):
    def __init__(self):
        super().__init__('move_turn_node')

        qos_profile_r = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=10)
        qos_profile_b = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=10)

        self.publisher = self.create_publisher(TwistStamped, '/cmd_vel', qos_profile_r)
        self.subscription = self.create_subscription(Odometry, '/odom', self.odom_callback, qos_profile_b)
        self.scan_subscription = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_b
        )

        # Movement & Rotation Parameters
        self.linear_speed = 0.15
        self.angular_speed = 0.5
        self.target_x = 1.0
        self.target_y = 1.0

        # Bug2 state machine
        self.state = 'MOVE_TO_TARGET'

        # Point A (start) and tracking
        self.start_x = None
        self.start_y = None

        # LaserScan and obstacle detection
        self.scan_data = None
        self.obstacle_threshold = 0.4
        self.m_line_tolerance = 0.1

        # Bug2: distance to goal when we hit the obstacle (for leave condition)
        self.hit_point_distance = None

        # Rotation tracking (for turn-left phase)
        self.initial_yaw = None
        self.previous_yaw = 0.0
        self.accumulated_angle = 0.0

    def euler_from_quaternion(self, q):
        """Converts quaternion to Euler yaw angle."""
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def scan_callback(self, msg):
        self.scan_data = msg

    def get_min_range_in_sector(self, angle_min_rad, angle_max_rad):
        """Return minimum range in a sector (angles in robot frame: 0=front, positive=left)."""
        if self.scan_data is None:
            return float('inf')
        ranges = list(self.scan_data.ranges)
        angle_min_scan = self.scan_data.angle_min
        angle_increment = self.scan_data.angle_increment
        inf = float('inf')
        min_range = inf
        for i, r in enumerate(ranges):
            if r != r or r < 0:  # NaN or negative
                continue
            angle = angle_min_scan + i * angle_increment
            # Normalize to [-pi, pi] to match robot frame
            while angle > math.pi:
                angle -= 2 * math.pi
            while angle < -math.pi:
                angle += 2 * math.pi
            if angle_min_rad <= angle <= angle_max_rad:
                if r < min_range:
                    min_range = r
        return min_range if min_range != inf else 10.0

    def obstacle_ahead(self):
        """True if obstacle in front sector."""
        # Front: roughly -35 to +35 degrees
        d = self.get_min_range_in_sector(-0.35, 0.35)
        return d < self.obstacle_threshold

    def obstacle_on_right(self):
        """True if obstacle in right sector (or front-right)."""
        # Right: -90° ± ~40°; front-right: -35° to -90°
        right = self.get_min_range_in_sector(-1.57 - 0.4, -1.57 + 0.4)
        front_right = self.get_min_range_in_sector(-0.9, -0.35)
        return right < self.obstacle_threshold or front_right < self.obstacle_threshold

    def obstacle_on_left(self):
        """True if obstacle in left sector (or front-left)."""
        left = self.get_min_range_in_sector(1.57 - 0.4, 1.57 + 0.4)
        front_left = self.get_min_range_in_sector(0.35, 0.9)
        return left < self.obstacle_threshold or front_left < self.obstacle_threshold

    def distance_to_goal(self, x, y):
        """Distance from (x, y) to target B."""
        return math.hypot(self.target_x - x, self.target_y - y)

    def distance_to_m_line(self, x, y):
        """Signed distance from (x, y) to the line from A to B (m-line)."""
        if self.start_x is None or self.start_y is None:
            return 0.0
        ax, ay = self.start_x, self.start_y
        bx, by = self.target_x, self.target_y
        # Vector A->B
        dx = bx - ax
        dy = by - ay
        # Vector A->point
        px = x - ax
        py = y - ay
        # Cross product (z) = dx*py - dy*px; length of (dx,dy) = L
        L = math.hypot(dx, dy)
        if L < 1e-9:
            return math.hypot(px, py)
        return (dx * py - dy * px) / L

    def is_on_m_line(self, x, y, tolerance=None):
        """True if (x, y) is within tolerance of the m-line."""
        if tolerance is None:
            tolerance = self.m_line_tolerance
        return abs(self.distance_to_m_line(x, y)) <= tolerance

    def get_angle_to_turn(self, current_x, current_y, current_yaw, target_x, target_y):
        """
        Shortest angle to face target. Positive = turn left, Negative = turn right.
        """
        target_yaw = math.atan2(target_y - current_y, target_x - current_x)
        angle_diff = target_yaw - current_yaw
        return math.atan2(math.sin(angle_diff), math.cos(angle_diff))

    def odom_callback(self, msg):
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
        current_yaw = self.euler_from_quaternion(msg.pose.pose.orientation)

        # Initialize point A on first odom
        if self.start_x is None and self.start_y is None:
            self.start_x = current_x
            self.start_y = current_y

        goal_dist = self.distance_to_goal(current_x, current_y)
        arrival_threshold = 0.15

        if self.state == 'STOP':
            self.publisher.publish(move_msg)
            return

        if self.state == 'MOVE_TO_TARGET':
            if goal_dist < arrival_threshold:
                self.state = 'STOP'
                self.get_logger().info('Goal reached.')
                self.publisher.publish(move_msg)
                return
            if self.obstacle_ahead():
                self.state = 'TURN_LEFT'
                self.initial_yaw = current_yaw
                self.get_logger().info('Obstacle ahead -> TURN_LEFT')
                move_msg.twist.angular.z = self.angular_speed
                self.publisher.publish(move_msg)
                return
            angle = self.get_angle_to_turn(
                current_x, current_y, current_yaw,
                self.target_x, self.target_y
            )
            if abs(angle) > 0.08:
                move_msg.twist.angular.z = self.angular_speed if angle > 0 else -self.angular_speed
            else:
                move_msg.twist.linear.x = self.linear_speed
            self.publisher.publish(move_msg)
            return

        if self.state == 'TURN_LEFT':
            if self.obstacle_on_right():
                self.state = 'FOLLOW_OBSTACLE'
                self.hit_point_distance = goal_dist
                self.get_logger().info('Obstacle on right -> FOLLOW_OBSTACLE')
                move_msg.twist.linear.x = self.linear_speed
                self.publisher.publish(move_msg)
                return
            move_msg.twist.angular.z = self.angular_speed
            self.publisher.publish(move_msg)
            return

        if self.state == 'FOLLOW_OBSTACLE':
            # Leave: back on m-line and closer to goal than at hit point
            if self.is_on_m_line(current_x, current_y) and goal_dist < self.hit_point_distance:
                self.state = 'MOVE_TO_TARGET'
                self.get_logger().info('Back on m-line -> MOVE_TO_TARGET')
                move_msg.twist.linear.x = self.linear_speed
                self.publisher.publish(move_msg)
                return
            # Keep obstacle on right: adjust turn
            min_right = min(
                self.get_min_range_in_sector(-1.57 - 0.4, -1.57 + 0.4),
                self.get_min_range_in_sector(-0.9, -0.35)
            )
            if min_right < self.obstacle_threshold * 0.7:
                move_msg.twist.linear.x = self.linear_speed * 0.5
                move_msg.twist.angular.z = self.angular_speed * 0.5
            elif min_right > self.obstacle_threshold * 1.2:
                move_msg.twist.linear.x = self.linear_speed * 0.6
                move_msg.twist.angular.z = -self.angular_speed * 0.4
            else:
                move_msg.twist.linear.x = self.linear_speed
            self.publisher.publish(move_msg)
            return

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
