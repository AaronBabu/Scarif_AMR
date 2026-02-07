"""Game master node for AMR Game.

Manages tasks, scoring, battery, and episode lifecycle.
"""

import math
import random
import uuid

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from nav_msgs.msg import Odometry
from std_srvs.srv import Empty
from visualization_msgs.msg import Marker, MarkerArray

from amr_game_msgs.msg import GameState, TaskInfo

from amr_game_master.zones import (
    ZONES, PICKUP_ZONES, DROPOFF_ZONES, ZONE_RADIUS,
)


class GameMasterNode(Node):
    """Manages game state, tasks, scoring, and episodes."""

    def __init__(self):
        super().__init__('game_master_node')

        # Parameters
        self.declare_parameter('task_points', 10)
        self.declare_parameter('task_time_limit', 60.0)
        self.declare_parameter('battery_drain_per_meter', 0.5)
        self.declare_parameter('battery_charge_rate', 5.0)
        self.declare_parameter('max_tasks_per_episode', 10)
        self.declare_parameter('episode_timeout', 300.0)

        self.task_points = self.get_parameter('task_points').value
        self.task_time_limit = self.get_parameter('task_time_limit').value
        self.battery_drain = self.get_parameter('battery_drain_per_meter').value
        self.charge_rate = self.get_parameter('battery_charge_rate').value
        self.max_tasks = self.get_parameter('max_tasks_per_episode').value
        self.episode_timeout = self.get_parameter('episode_timeout').value

        # Game state
        self.score = 0
        self.battery_pct = 100.0
        self.episode_active = True
        self.tasks_completed = 0
        self.episode_start_time = self.get_clock().now()

        # Task state
        self.current_task = None
        self.pending_tasks = []
        self.task_phase = 'goto_pickup'  # goto_pickup or goto_dropoff

        # Position tracking
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.last_x = 0.0
        self.last_y = 0.0
        self.has_first_odom = False

        # Subscribers
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub_odom = self.create_subscription(
            Odometry, '/odom', self.odom_callback, qos)

        # Publishers
        self.pub_game_state = self.create_publisher(GameState, '/game_state', 10)
        self.pub_zone_markers = self.create_publisher(
            MarkerArray, '/zone_markers', 10)

        # Services
        self.srv_reset = self.create_service(
            Empty, '/reset_episode', self.reset_episode_callback)

        # Timer: publish game state at 1 Hz
        self.timer = self.create_timer(1.0, self.tick)

        # Generate first task
        self._generate_task()

        self.get_logger().info('Game master node started')

    def odom_callback(self, msg: Odometry):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y

        if not self.has_first_odom:
            self.last_x = self.robot_x
            self.last_y = self.robot_y
            self.has_first_odom = True
            return

        # Track distance for battery drain
        dx = self.robot_x - self.last_x
        dy = self.robot_y - self.last_y
        dist = math.sqrt(dx * dx + dy * dy)

        if dist > 0.001:
            self.battery_pct -= dist * self.battery_drain
            self.battery_pct = max(0.0, self.battery_pct)
            self.last_x = self.robot_x
            self.last_y = self.robot_y

    def tick(self):
        if not self.episode_active:
            self._publish_state()
            return

        # Check episode timeout
        elapsed = (self.get_clock().now() - self.episode_start_time).nanoseconds / 1e9
        if elapsed > self.episode_timeout:
            self.get_logger().info('Episode timeout reached')
            self.episode_active = False
            self._publish_state()
            return

        # Check battery
        if self.battery_pct <= 0.0:
            self.get_logger().info('Battery depleted!')
            self.episode_active = False
            self._publish_state()
            return

        # Check charger zone
        if self._robot_in_zone('CHARGER'):
            self.battery_pct = min(100.0, self.battery_pct + self.charge_rate)

        # Check task completion
        if self.current_task:
            self._check_task_progress()

            # Update time remaining
            if self.current_task:
                self.current_task.time_remaining -= 1.0
                if self.current_task.time_remaining <= 0.0:
                    self.get_logger().info(
                        f'Task {self.current_task.task_id} timed out')
                    self._generate_task()

        # Check max tasks
        if self.tasks_completed >= self.max_tasks:
            self.get_logger().info('All tasks completed!')
            self.episode_active = False

        self._publish_state()

    def _check_task_progress(self):
        if self.task_phase == 'goto_pickup':
            if self._robot_in_zone(self.current_task.pickup_zone):
                self.get_logger().info(
                    f'Pickup reached: {self.current_task.pickup_zone}')
                self.task_phase = 'goto_dropoff'
        elif self.task_phase == 'goto_dropoff':
            if self._robot_in_zone(self.current_task.dropoff_zone):
                self.get_logger().info(
                    f'Dropoff reached: {self.current_task.dropoff_zone} '
                    f'+{self.current_task.points} points!')
                self.score += self.current_task.points
                self.tasks_completed += 1
                self._generate_task()

    def _robot_in_zone(self, zone_name: str) -> bool:
        if zone_name not in ZONES:
            return False
        zx, zy = ZONES[zone_name]
        dx = self.robot_x - zx
        dy = self.robot_y - zy
        return math.sqrt(dx * dx + dy * dy) < ZONE_RADIUS

    def _generate_task(self):
        pickup = random.choice(PICKUP_ZONES)
        dropoff = random.choice(DROPOFF_ZONES)
        task = TaskInfo()
        task.task_id = str(uuid.uuid4())[:8]
        task.pickup_zone = pickup
        task.dropoff_zone = dropoff
        task.time_remaining = self.task_time_limit
        task.points = self.task_points
        self.current_task = task
        self.task_phase = 'goto_pickup'
        self.get_logger().info(
            f'New task: {pickup} -> {dropoff} ({task.task_id})')

    def _publish_state(self):
        msg = GameState()
        msg.score = self.score
        msg.battery_pct = self.battery_pct
        msg.episode_active = self.episode_active
        if self.current_task:
            msg.current_task = self.current_task
        else:
            msg.current_task = TaskInfo()
        msg.pending_tasks = self.pending_tasks
        self.pub_game_state.publish(msg)
        self._publish_zone_markers()

    def _publish_zone_markers(self):
        zone_colors = {
            'START':     (0.0, 0.8, 0.0),
            'PICKUP_A':  (0.9, 0.9, 0.0),
            'PICKUP_B':  (1.0, 0.6, 0.0),
            'DROPOFF_1': (0.0, 0.0, 0.9),
            'DROPOFF_2': (0.6, 0.0, 0.8),
            'CHARGER':   (0.0, 0.8, 0.8),
        }
        ma = MarkerArray()
        for i, (name, (x, y)) in enumerate(ZONES.items()):
            # Zone circle
            m = Marker()
            m.header.frame_id = 'odom'
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = 'zones'
            m.id = i
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = x
            m.pose.position.y = y
            m.pose.position.z = 0.005
            m.scale.x = ZONE_RADIUS * 2.0
            m.scale.y = ZONE_RADIUS * 2.0
            m.scale.z = 0.01
            r, g, b = zone_colors.get(name, (0.5, 0.5, 0.5))
            m.color.r = r
            m.color.g = g
            m.color.b = b
            m.color.a = 0.6
            m.lifetime.sec = 0
            ma.markers.append(m)

            # Zone label
            t = Marker()
            t.header.frame_id = 'odom'
            t.header.stamp = self.get_clock().now().to_msg()
            t.ns = 'zone_labels'
            t.id = i
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            t.pose.position.x = x
            t.pose.position.y = y
            t.pose.position.z = 0.3
            t.scale.z = 0.3
            t.color.r = 1.0
            t.color.g = 1.0
            t.color.b = 1.0
            t.color.a = 1.0
            t.text = name
            t.lifetime.sec = 0
            ma.markers.append(t)

        # Goal marker — highlight current target
        if self.current_task:
            target = (self.current_task.pickup_zone
                      if self.task_phase == 'goto_pickup'
                      else self.current_task.dropoff_zone)
            if target in ZONES:
                gx, gy = ZONES[target]
                gm = Marker()
                gm.header.frame_id = 'odom'
                gm.header.stamp = self.get_clock().now().to_msg()
                gm.ns = 'goal'
                gm.id = 0
                gm.type = Marker.CYLINDER
                gm.action = Marker.ADD
                gm.pose.position.x = gx
                gm.pose.position.y = gy
                gm.pose.position.z = 0.01
                gm.scale.x = ZONE_RADIUS * 2.5
                gm.scale.y = ZONE_RADIUS * 2.5
                gm.scale.z = 0.005
                gm.color.r = 1.0
                gm.color.g = 1.0
                gm.color.b = 1.0
                gm.color.a = 0.4
                gm.lifetime.sec = 2
                ma.markers.append(gm)

        self.pub_zone_markers.publish(ma)

    def reset_episode_callback(self, request, response):
        self.get_logger().info('Resetting episode')
        self.score = 0
        self.battery_pct = 100.0
        self.episode_active = True
        self.tasks_completed = 0
        self.episode_start_time = self.get_clock().now()
        self._generate_task()
        return response


def main(args=None):
    rclpy.init(args=args)
    node = GameMasterNode()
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
