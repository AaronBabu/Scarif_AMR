"""Closed-loop motion executor for AMR Game.

Receives ActionCommand messages and executes them using odometry feedback
with P-controllers for turn and drive phases.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

from amr_game_msgs.msg import ActionCommand, ObservationState, GameState, TaskInfo

from amr_action_executor.lidar_utils import bin_lidar, check_forward_clearance


def yaw_from_quaternion(q):
    """Extract yaw angle from a quaternion."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle):
    """Normalize angle to [-pi, pi]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class ExecutorNode(Node):
    """Executes ActionCommand messages with closed-loop control."""

    def __init__(self):
        super().__init__('executor_node')

        # Parameters
        self.declare_parameter('turn_kp', 2.0)
        self.declare_parameter('drive_kp', 1.0)
        self.declare_parameter('turn_tolerance', 0.05)
        self.declare_parameter('drive_tolerance', 0.05)
        self.declare_parameter('obstacle_distance', 0.3)
        self.declare_parameter('stuck_timeout', 3.0)
        self.declare_parameter('recovery_backup', 0.3)
        self.declare_parameter('recovery_turn', 0.785)  # 45 degrees
        self.declare_parameter('control_rate', 20.0)

        self.turn_kp = self.get_parameter('turn_kp').value
        self.drive_kp = self.get_parameter('drive_kp').value
        self.turn_tolerance = self.get_parameter('turn_tolerance').value
        self.drive_tolerance = self.get_parameter('drive_tolerance').value
        self.obstacle_distance = self.get_parameter('obstacle_distance').value
        self.stuck_timeout = self.get_parameter('stuck_timeout').value
        self.recovery_backup = self.get_parameter('recovery_backup').value
        self.recovery_turn = self.get_parameter('recovery_turn').value
        control_rate = self.get_parameter('control_rate').value

        # State
        self.current_odom = None
        self.current_lidar_ranges = []
        self.current_game_state = None
        self.executing = False
        self.last_action = ActionCommand()
        self.last_action_succeeded = True
        self.initial_obs_published = False

        # Execution state
        self.phase = 'idle'  # idle, turning, driving, recovery_backup, recovery_turn
        self.target_yaw = 0.0
        self.target_distance = 0.0
        self.start_x = 0.0
        self.start_y = 0.0
        self.commanded_speed = 0.3
        self.stuck_start_time = None

        # Subscribers
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub_action = self.create_subscription(
            ActionCommand, '/policy/action', self.action_callback, 10)
        self.sub_odom = self.create_subscription(
            Odometry, '/odom', self.odom_callback, qos)
        self.sub_lidar = self.create_subscription(
            LaserScan, '/lidar', self.lidar_callback, qos)
        self.sub_game_state = self.create_subscription(
            GameState, '/game_state', self.game_state_callback, 10)

        # Publishers
        self.pub_cmd_vel = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_result = self.create_publisher(Bool, '/executor/result', 10)
        self.pub_observation = self.create_publisher(
            ObservationState, '/observation', 10)

        # Control loop timer
        self.timer = self.create_timer(1.0 / control_rate, self.control_loop)

        self.get_logger().info('Executor node started')

    def odom_callback(self, msg: Odometry):
        self.current_odom = msg
        if not self.initial_obs_published:
            self.initial_obs_published = True
            self.get_logger().info('First odom received, publishing initial observation')
            self._publish_observation()

    def lidar_callback(self, msg: LaserScan):
        self.current_lidar_ranges = list(msg.ranges)

    def game_state_callback(self, msg: GameState):
        self.current_game_state = msg

    def action_callback(self, msg: ActionCommand):
        if self.executing:
            self.get_logger().warn('Ignoring action: already executing')
            return

        if self.current_odom is None:
            self.get_logger().warn('Ignoring action: no odometry available')
            return

        self.last_action = msg
        self.executing = True
        self.commanded_speed = max(0.05, min(msg.speed_mps, 1.0))

        yaw = yaw_from_quaternion(self.current_odom.pose.pose.orientation)
        self.target_yaw = normalize_angle(yaw + msg.d_turn_radians)
        self.target_distance = msg.d_forward_meters
        self.start_x = self.current_odom.pose.pose.position.x
        self.start_y = self.current_odom.pose.pose.position.y
        self.stuck_start_time = None

        if abs(msg.d_turn_radians) > self.turn_tolerance:
            self.phase = 'turning'
        elif abs(msg.d_forward_meters) > self.drive_tolerance:
            self.phase = 'driving'
        else:
            self._finish_execution(True)

        self.get_logger().info(
            f'Executing: turn={msg.d_turn_radians:.2f}rad, '
            f'drive={msg.d_forward_meters:.2f}m, speed={msg.speed_mps:.2f}m/s '
            f'reason="{msg.reason}"')

    def control_loop(self):
        if self.phase == 'idle' or self.current_odom is None:
            return

        odom = self.current_odom
        yaw = yaw_from_quaternion(odom.pose.pose.orientation)
        x = odom.pose.pose.position.x
        y = odom.pose.pose.position.y

        cmd = Twist()

        if self.phase == 'turning':
            yaw_error = normalize_angle(self.target_yaw - yaw)
            if abs(yaw_error) < self.turn_tolerance:
                # Turn complete, move to drive phase
                self.start_x = x
                self.start_y = y
                if abs(self.target_distance) > self.drive_tolerance:
                    self.phase = 'driving'
                else:
                    self._finish_execution(True)
                    return
            else:
                cmd.angular.z = self.turn_kp * yaw_error
                cmd.angular.z = max(-2.0, min(2.0, cmd.angular.z))

        elif self.phase == 'driving':
            # Safety check
            if self.target_distance > 0 and not check_forward_clearance(
                    self.current_lidar_ranges,
                    min_distance=self.obstacle_distance):
                self.get_logger().warn('Obstacle detected! Stopping.')
                self._stop_robot()
                self._finish_execution(False)
                return

            dx = x - self.start_x
            dy = y - self.start_y
            traveled = math.sqrt(dx * dx + dy * dy)
            remaining = abs(self.target_distance) - traveled

            if remaining < self.drive_tolerance:
                self._finish_execution(True)
                return

            speed = self.drive_kp * remaining
            speed = min(speed, self.commanded_speed)
            speed = max(speed, 0.05)

            if self.target_distance < 0:
                speed = -speed

            cmd.linear.x = speed

            # Stuck detection
            vel = odom.twist.twist
            speed_actual = math.sqrt(vel.linear.x**2 + vel.linear.y**2)
            if speed_actual < 0.01:
                if self.stuck_start_time is None:
                    self.stuck_start_time = self.get_clock().now()
                else:
                    elapsed = (self.get_clock().now() - self.stuck_start_time).nanoseconds / 1e9
                    if elapsed > self.stuck_timeout:
                        self.get_logger().warn('Robot stuck! Starting recovery.')
                        self.phase = 'recovery_backup'
                        self.start_x = x
                        self.start_y = y
                        self.stuck_start_time = None
                        return
            else:
                self.stuck_start_time = None

        elif self.phase == 'recovery_backup':
            dx = x - self.start_x
            dy = y - self.start_y
            traveled = math.sqrt(dx * dx + dy * dy)
            if traveled >= self.recovery_backup:
                self.phase = 'recovery_turn'
                self.target_yaw = normalize_angle(yaw + self.recovery_turn)
                return
            cmd.linear.x = -0.2

        elif self.phase == 'recovery_turn':
            yaw_error = normalize_angle(self.target_yaw - yaw)
            if abs(yaw_error) < self.turn_tolerance:
                self._finish_execution(False)
                return
            cmd.angular.z = self.turn_kp * yaw_error
            cmd.angular.z = max(-2.0, min(2.0, cmd.angular.z))

        self.pub_cmd_vel.publish(cmd)

    def _stop_robot(self):
        cmd = Twist()
        self.pub_cmd_vel.publish(cmd)

    def _finish_execution(self, succeeded: bool):
        self._stop_robot()
        self.phase = 'idle'
        self.executing = False
        self.last_action_succeeded = succeeded

        result = Bool()
        result.data = succeeded
        self.pub_result.publish(result)

        self._publish_observation()

        self.get_logger().info(f'Execution finished: succeeded={succeeded}')

    def _publish_observation(self):
        if self.current_odom is None:
            return

        obs = ObservationState()
        obs.pose = self.current_odom.pose.pose
        obs.velocity = self.current_odom.twist.twist

        if self.current_game_state:
            obs.battery = self.current_game_state.battery_pct
            obs.score = self.current_game_state.score
            obs.task = self.current_game_state.current_task
        else:
            obs.battery = 100.0
            obs.score = 0
            obs.task = TaskInfo()

        histogram = bin_lidar(self.current_lidar_ranges, 36)
        # Replace inf with max range for message
        obs.lidar_histogram = [min(r, 8.0) for r in histogram]
        obs.last_action = self.last_action
        obs.last_action_succeeded = self.last_action_succeeded

        self.pub_observation.publish(obs)


def main(args=None):
    rclpy.init(args=args)
    node = ExecutorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
