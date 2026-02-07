"""Heuristic policy adapter: atan2-based navigation to task goal."""

import math

from amr_game_msgs.msg import ActionCommand, ObservationState
from amr_game_master.zones import ZONES


def yaw_from_quaternion(q):
    """Extract yaw from quaternion."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def compute_action(obs: ObservationState) -> ActionCommand:
    """Compute a heuristic action to navigate toward the current task goal.

    Strategy: Turn toward goal, then drive forward.
    If battery is low (<20%), navigate to charger instead.
    """
    cmd = ActionCommand()

    # Determine goal zone
    goal_zone = None
    if obs.battery < 20.0:
        goal_zone = 'CHARGER'
        cmd.reason = 'battery low, heading to charger'
    elif obs.task.pickup_zone and obs.task.dropoff_zone:
        # Check if we're at the pickup zone
        px, py = ZONES.get(obs.task.pickup_zone, (0.0, 0.0))
        dx = obs.pose.position.x - px
        dy = obs.pose.position.y - py
        dist_to_pickup = math.sqrt(dx * dx + dy * dy)

        if dist_to_pickup < 0.5:
            goal_zone = obs.task.dropoff_zone
            cmd.reason = f'picked up, heading to {obs.task.dropoff_zone}'
        else:
            goal_zone = obs.task.pickup_zone
            cmd.reason = f'heading to pickup {obs.task.pickup_zone}'
    else:
        goal_zone = 'START'
        cmd.reason = 'no task, returning to start'

    if goal_zone not in ZONES:
        cmd.d_forward_meters = 0.0
        cmd.d_turn_radians = 0.0
        cmd.speed_mps = 0.0
        cmd.reason = 'unknown goal zone'
        return cmd

    gx, gy = ZONES[goal_zone]
    rx = obs.pose.position.x
    ry = obs.pose.position.y

    dx = gx - rx
    dy = gy - ry
    distance = math.sqrt(dx * dx + dy * dy)

    if distance < 0.3:
        cmd.d_forward_meters = 0.0
        cmd.d_turn_radians = 0.0
        cmd.speed_mps = 0.0
        cmd.reason = f'arrived at {goal_zone}'
        return cmd

    # Compute heading to goal
    target_yaw = math.atan2(dy, dx)
    current_yaw = yaw_from_quaternion(obs.pose.orientation)
    yaw_error = target_yaw - current_yaw

    # Normalize to [-pi, pi]
    while yaw_error > math.pi:
        yaw_error -= 2.0 * math.pi
    while yaw_error < -math.pi:
        yaw_error += 2.0 * math.pi

    # Clamp forward distance to max 2m steps
    forward = min(distance, 2.0)

    # Check forward lidar clearance
    front_bins = list(obs.lidar_histogram[17:19])  # roughly forward
    min_front = min(front_bins) if len(front_bins) > 0 else 8.0
    if min_front < 0.5:
        # Obstacle ahead, turn more aggressively
        forward = min(forward, 0.3)
        if abs(yaw_error) < 0.3:
            yaw_error = 0.5 if yaw_error >= 0 else -0.5

    cmd.d_turn_radians = yaw_error
    cmd.d_forward_meters = forward
    cmd.speed_mps = 0.3

    return cmd
