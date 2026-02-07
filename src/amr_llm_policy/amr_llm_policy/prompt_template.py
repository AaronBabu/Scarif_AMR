"""Prompt template for formatting observations into LLM prompts."""

import json
from amr_game_msgs.msg import ObservationState


def format_observation_prompt(obs: ObservationState) -> str:
    """Format an ObservationState into a structured LLM prompt."""
    obs_dict = {
        'position': {
            'x': round(obs.pose.position.x, 3),
            'y': round(obs.pose.position.y, 3),
        },
        'battery_pct': round(obs.battery, 1),
        'score': obs.score,
        'task': {
            'pickup_zone': obs.task.pickup_zone,
            'dropoff_zone': obs.task.dropoff_zone,
            'time_remaining': round(obs.task.time_remaining, 1),
            'points': obs.task.points,
        },
        'lidar_histogram_36bins': [round(v, 2) for v in obs.lidar_histogram],
        'last_action': {
            'd_forward_meters': round(obs.last_action.d_forward_meters, 3),
            'd_turn_radians': round(obs.last_action.d_turn_radians, 3),
            'speed_mps': round(obs.last_action.speed_mps, 3),
        },
        'last_action_succeeded': obs.last_action_succeeded,
    }

    prompt = f"""You are controlling an AMR (Autonomous Mobile Robot) in a warehouse.

Current observation:
{json.dumps(obs_dict, indent=2)}

Zone positions:
- START: (0, 0)
- PICKUP_A: (3, 3)
- PICKUP_B: (-3, 3)
- DROPOFF_1: (3, -3)
- DROPOFF_2: (-3, -3)
- CHARGER: (0, -3)

Your task: Navigate to the pickup zone, then to the dropoff zone to score points.
If battery is below 20%, go to CHARGER first.
Avoid obstacles (lidar values < 0.5m indicate nearby obstacles).

Respond with ONLY a JSON object in this exact format:
{{
  "d_forward_meters": <float between -2.0 and 2.0>,
  "d_turn_radians": <float between -3.14 and 3.14>,
  "speed_mps": <float between 0.0 and 1.0>,
  "reason": "<brief explanation>"
}}"""

    return prompt
