import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


class Bug2(Node):
    """
    Classic Bug2 algorithm.

    States:
      MOVE_TO_TARGET  – align to goal, then move straight toward it
      TURN_LEFT       – rotate CCW in place until the path ahead is clear
                        AND the wall is confirmed on the right side
      FOLLOW_WALL     – keep the wall on the RIGHT while circumnavigating
      STOP            – goal reached, publish zero velocity
    """

    # ── tuneable parameters ───────────────────────────────────────────────────
    LINEAR_SPEED    = 0.12   # m/s  – forward speed (slower = more stable)
    ANGULAR_SPEED   = 0.35   # rad/s – turning speed

    TARGET_X = 1.0
    TARGET_Y = 1.0

    ARRIVAL_DIST    = 0.25   # m   – goal reached threshold
    # Single obstacle distance used everywhere so behaviour is consistent
    OBSTACLE_DIST   = 0.2   # m   – obstacle/wall detection threshold
    # Desired following distance is LESS than detection threshold
    # so the robot stays close without triggering the "too far" band
    WALL_DIST       = 0.1   # m   – desired wall separation (< OBSTACLE_DIST)
    M_LINE_TOL      = 0.12   # m   – perpendicular tolerance to m-line
    MIN_WALL_TRAVEL = 1.0    # m   – min travel before leave check (increased)
    MIN_TURN_DEG    = 45.0   # °   – min rotation before accepting wall-on-right

    def __init__(self):
        super().__init__('move_turn_node')

        qos_r = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,    depth=10)
        qos_b = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=10)

        self.pub_vel  = self.create_publisher(Twist, '/cmd_vel', qos_r)
        self.sub_odom = self.create_subscription(Odometry,  '/odom', self._odom_cb, qos_b)
        self.sub_scan = self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_b)

        self.scan: LaserScan | None = None

        # robot pose (updated each odom tick)
        self.x   = 0.0
        self.y   = 0.0
        self.yaw = 0.0

        # m-line start point (set on first odom)
        self.start_x: float | None = None
        self.start_y: float | None = None

        # state machine
        self.state = 'MOVE_TO_TARGET'

        # hit-point saved when obstacle first detected
        self.hit_x:    float | None = None
        self.hit_y:    float | None = None
        self.hit_dist: float | None = None

        # TURN_LEFT bookkeeping
        self.prev_yaw    = 0.0
        self.turned_deg  = 0.0   # degrees accumulated in TURN_LEFT

        # FOLLOW_WALL bookkeeping
        self.wall_travel = 0.0   # metres since entering FOLLOW_WALL

        self.get_logger().info(
            f'Bug2 ready.  Goal = ({self.TARGET_X}, {self.TARGET_Y})'
        )

    # ─────────────────────────────────────────────────────────────────────────
    # Callbacks
    # ─────────────────────────────────────────────────────────────────────────

    def _scan_cb(self, msg: LaserScan):
        self.scan = msg

    def _odom_cb(self, msg: Odometry):
        prev_x, prev_y = self.x, self.y

        self.x   = msg.pose.pose.position.x
        self.y   = msg.pose.pose.position.y
        q        = msg.pose.pose.orientation
        siny     = 2.0 * (q.w * q.z + q.x * q.y)
        cosy     = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny, cosy)

        # initialise start point
        if self.start_x is None:
            self.start_x  = self.x
            self.start_y  = self.y
            self.prev_yaw = self.yaw
            self.get_logger().info(
                f'Start A=({self.x:.2f},{self.y:.2f})  Goal B=({self.TARGET_X},{self.TARGET_Y})'
            )

        if self.scan is None:
            return   # wait for first scan

        step = math.hypot(self.x - prev_x, self.y - prev_y)
        self._run(step)

    # ─────────────────────────────────────────────────────────────────────────
    # LiDAR helpers  (all angles: 0° = front, +° = left, −° = right)
    # ─────────────────────────────────────────────────────────────────────────

    def _min_range(self, centre_deg: float, half_width_deg: float = 15.0) -> float:
        """Minimum valid range in a cone. Returns large number if nothing there."""
        s   = self.scan
        c   = math.radians(centre_deg)
        hw  = math.radians(half_width_deg)
        best = 99.0
        for i, r in enumerate(s.ranges):
            if math.isnan(r) or r < s.range_min or r > s.range_max:
                continue
            a = s.angle_min + i * s.angle_increment
            a = math.atan2(math.sin(a), math.cos(a))   # normalise to ±π
            if abs(math.atan2(math.sin(a - c), math.cos(a - c))) <= hw:
                best = min(best, r)
        return best

    def _front(self)       -> float: return self._min_range(   0.0, 25.0)  # ±25° front cone
    def _front_right(self) -> float: return self._min_range( -45.0, 15.0)  # ±15° at -45°
    def _right(self)       -> float: return self._min_range( -90.0, 20.0)  # ±20° at -90°

    def _obstacle_ahead(self) -> bool:
        return self._front() < self.OBSTACLE_DIST

    def _wall_on_right(self) -> bool:
        return (self._right()       < self.OBSTACLE_DIST or
                self._front_right() < self.OBSTACLE_DIST)

    # ─────────────────────────────────────────────────────────────────────────
    # Geometry helpers
    # ─────────────────────────────────────────────────────────────────────────

    def _dist_goal(self) -> float:
        return math.hypot(self.TARGET_X - self.x, self.TARGET_Y - self.y)

    def _on_m_line(self) -> bool:
        """True when the robot is within M_LINE_TOL of the A→B line segment."""
        if self.start_x is None:
            return False
        ax, ay = self.start_x, self.start_y
        dx, dy = self.TARGET_X - ax, self.TARGET_Y - ay
        L = math.hypot(dx, dy)
        if L < 1e-6:
            return False
        perp = abs(dx * (self.y - ay) - dy * (self.x - ax)) / L
        return perp < self.M_LINE_TOL

    def _heading_err(self) -> float:
        """Signed shortest angle from current yaw to the goal direction."""
        desired = math.atan2(self.TARGET_Y - self.y, self.TARGET_X - self.x)
        diff = desired - self.yaw
        return math.atan2(math.sin(diff), math.cos(diff))

    # ─────────────────────────────────────────────────────────────────────────
    # Publish helper
    # ─────────────────────────────────────────────────────────────────────────

    def _cmd(self, v: float, w: float):
        msg = Twist()
        msg.linear.x  = float(v)
        msg.angular.z = float(w)
        self.pub_vel.publish(msg)

    # ─────────────────────────────────────────────────────────────────────────
    # State machine
    # ─────────────────────────────────────────────────────────────────────────

    def _run(self, step: float):

        # ── STOP ─────────────────────────────────────────────────────────────
        if self.state == 'STOP':
            self._cmd(0.0, 0.0)
            return

        # ── MOVE_TO_TARGET ────────────────────────────────────────────────────
        if self.state == 'MOVE_TO_TARGET':
            # Goal reached?
            if self._dist_goal() < self.ARRIVAL_DIST:
                self._cmd(0.0, 0.0)
                self.state = 'STOP'
                self.get_logger().info(
                    f'Goal reached!  pos=({self.x:.2f},{self.y:.2f})'
                )
                return

            err = self._heading_err()

            # Phase 1: rotate in place until facing the goal
            if abs(err) > 0.10:          # ~6°
                w = self.ANGULAR_SPEED if err > 0 else -self.ANGULAR_SPEED
                self._cmd(0.0, w)
                return

            # Phase 2: moving forward – check obstacle
            if self._obstacle_ahead():
                self.hit_x    = self.x
                self.hit_y    = self.y
                self.hit_dist = self._dist_goal()
                self.prev_yaw    = self.yaw
                self.turned_deg  = 0.0
                self.state = 'TURN_LEFT'
                self._cmd(0.0, 0.0)
                self.get_logger().info(
                    f'Obstacle! Hit=({self.x:.2f},{self.y:.2f})  '
                    f'd_goal={self.hit_dist:.2f}  → TURN_LEFT'
                )
                return

            # Move forward (tiny heading correction only)
            self._cmd(self.LINEAR_SPEED, 0.0)
            return

        # ── TURN_LEFT ─────────────────────────────────────────────────────────
        # Rotate CCW until the obstacle is cleared AND the wall is on the right.
        if self.state == 'TURN_LEFT':
            delta = math.atan2(
                math.sin(self.yaw - self.prev_yaw),
                math.cos(self.yaw - self.prev_yaw)
            )
            self.turned_deg += math.degrees(abs(delta))
            self.prev_yaw = self.yaw

            past_min = self.turned_deg >= self.MIN_TURN_DEG

            if past_min and not self._obstacle_ahead() and self._wall_on_right():
                self.wall_travel = 0.0
                self.state = 'FOLLOW_WALL'
                self._cmd(0.0, 0.0)
                self.get_logger().info(
                    f'Turned {self.turned_deg:.1f}°, wall on right  → FOLLOW_WALL'
                )
                return

            if self.turned_deg >= 360.0:
                self._cmd(0.0, 0.0)
                self.state = 'STOP'
                self.get_logger().warn('Full rotation, no exit found – STOP')
                return

            self._cmd(0.0, self.ANGULAR_SPEED)
            return

        # ── FOLLOW_WALL ───────────────────────────────────────────────────────
        # Keep the wall on the RIGHT.  Leave when back on m-line AND closer to goal.
        if self.state == 'FOLLOW_WALL':
            self.wall_travel += step

            # Goal reached while following?
            if self._dist_goal() < self.ARRIVAL_DIST:
                self._cmd(0.0, 0.0)
                self.state = 'STOP'
                self.get_logger().info('Goal reached during wall-follow!  STOP.')
                return

            # Leave condition: on m-line, past min travel, closer to goal
            if (self.wall_travel >= self.MIN_WALL_TRAVEL
                    and self._on_m_line()
                    and self.hit_dist is not None
                    and self._dist_goal() < self.hit_dist):
                self.state = 'MOVE_TO_TARGET'
                self._cmd(0.0, 0.0)
                self.get_logger().info(
                    f'Back on m-line  d={self._dist_goal():.2f}  → MOVE_TO_TARGET'
                )
                return

            # Wall-follow control — keep wall on the RIGHT at WALL_DIST.
            # Priority: front blocked > too close > wall gone > slightly far > straight
            front = self._front()
            right = self._right()
            fr    = self._front_right()
            d_wall = min(right, fr)   # closest reading on the right side

            if front < self.OBSTACLE_DIST:
                # Wall/corner ahead → stop and turn left in place
                self._cmd(0.0, self.ANGULAR_SPEED)

            elif d_wall < self.WALL_DIST * 0.6:
                # Very close to wall → slow down and steer hard left
                self._cmd(self.LINEAR_SPEED * 0.3, self.ANGULAR_SPEED * 0.8)

            elif d_wall < self.WALL_DIST:
                # Slightly close → gentle left
                self._cmd(self.LINEAR_SPEED * 0.6, self.ANGULAR_SPEED * 0.3)

            elif d_wall > self.WALL_DIST * 2.5:
                # Wall completely gone (convex corner) → steer right to re-acquire
                self._cmd(self.LINEAR_SPEED * 0.4, -self.ANGULAR_SPEED * 0.5)

            elif d_wall > self.WALL_DIST * 1.4:
                # Drifting away from wall → gentle right nudge
                self._cmd(self.LINEAR_SPEED * 0.8, -self.ANGULAR_SPEED * 0.2)

            else:
                # Good distance band → go straight
                self._cmd(self.LINEAR_SPEED, 0.0)
            return

        # fallback
        self._cmd(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = Bug2()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node._cmd(0.0, 0.0)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()