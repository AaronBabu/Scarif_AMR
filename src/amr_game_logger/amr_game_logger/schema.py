"""Schema utilities for JSONL log records."""

from amr_game_msgs.msg import ActionCommand, ObservationState, GameState


def observation_to_dict(obs: ObservationState) -> dict:
    """Convert ObservationState message to a serializable dict."""
    return {
        'pose': {
            'x': obs.pose.position.x,
            'y': obs.pose.position.y,
            'z': obs.pose.position.z,
        },
        'velocity': {
            'linear_x': obs.velocity.linear.x,
            'linear_y': obs.velocity.linear.y,
            'angular_z': obs.velocity.angular.z,
        },
        'battery': obs.battery,
        'score': obs.score,
        'task': {
            'task_id': obs.task.task_id,
            'pickup_zone': obs.task.pickup_zone,
            'dropoff_zone': obs.task.dropoff_zone,
            'time_remaining': obs.task.time_remaining,
            'points': obs.task.points,
        },
        'lidar_histogram': list(obs.lidar_histogram),
        'last_action_succeeded': obs.last_action_succeeded,
    }


def action_to_dict(action: ActionCommand) -> dict:
    """Convert ActionCommand message to a serializable dict."""
    return {
        'd_forward_meters': action.d_forward_meters,
        'd_turn_radians': action.d_turn_radians,
        'speed_mps': action.speed_mps,
        'reason': action.reason,
    }


def game_state_to_dict(gs: GameState) -> dict:
    """Convert GameState message to a serializable dict."""
    return {
        'score': gs.score,
        'battery_pct': gs.battery_pct,
        'episode_active': gs.episode_active,
        'current_task': {
            'task_id': gs.current_task.task_id,
            'pickup_zone': gs.current_task.pickup_zone,
            'dropoff_zone': gs.current_task.dropoff_zone,
        },
    }


def validate_step_record(record: dict) -> bool:
    """Validate that a step record has required fields."""
    required = ['step', 'timestamp', 'observation', 'action', 'result']
    return all(k in record for k in required)
