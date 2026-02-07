"""JSONL logger node for AMR Game.

Records each step (observation, action, result) to a JSONL file.
"""

import json
import os
import time
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

from amr_game_msgs.msg import ActionCommand, ObservationState, GameState

from amr_game_logger.schema import (
    observation_to_dict, action_to_dict, game_state_to_dict,
)


class LoggerNode(Node):
    """Records game steps to JSONL log files."""

    def __init__(self):
        super().__init__('logger_node')

        self.declare_parameter('log_dir', '~/.amr_game_logs')

        log_dir = self.get_parameter('log_dir').value
        self.log_dir = Path(os.path.expanduser(log_dir))
        self.log_dir.mkdir(parents=True, exist_ok=True)

        # State
        self.step_count = 0
        self.latest_obs = None
        self.latest_action = None
        self.latest_game_state = None
        self.log_file = None
        self.episode_active = False

        self._open_log_file()

        # Subscribers
        self.sub_obs = self.create_subscription(
            ObservationState, '/observation', self.obs_callback, 10)
        self.sub_action = self.create_subscription(
            ActionCommand, '/policy/action', self.action_callback, 10)
        self.sub_result = self.create_subscription(
            Bool, '/executor/result', self.result_callback, 10)
        self.sub_game_state = self.create_subscription(
            GameState, '/game_state', self.game_state_callback, 10)

        self.get_logger().info(
            f'Logger node started. Logging to {self.log_dir}')

    def _open_log_file(self):
        if self.log_file:
            self.log_file.close()
        ts = datetime.now().strftime('%Y%m%d_%H%M%S')
        path = self.log_dir / f'episode_{ts}.jsonl'
        self.log_file = open(path, 'w')
        self.step_count = 0
        self.get_logger().info(f'Opened log file: {path}')

    def obs_callback(self, msg: ObservationState):
        self.latest_obs = msg

    def action_callback(self, msg: ActionCommand):
        self.latest_action = msg

    def game_state_callback(self, msg: GameState):
        # Detect episode transitions
        if self.episode_active and not msg.episode_active:
            self.get_logger().info('Episode ended, opening new log file')
            self._open_log_file()
        self.episode_active = msg.episode_active
        self.latest_game_state = msg

    def result_callback(self, msg: Bool):
        """Write a step record when execution result arrives."""
        if self.latest_obs is None or self.latest_action is None:
            return

        self.step_count += 1

        record = {
            'step': self.step_count,
            'timestamp': time.time(),
            'observation': observation_to_dict(self.latest_obs),
            'action': action_to_dict(self.latest_action),
            'result': {
                'collision': not msg.data,
                'succeeded': msg.data,
            },
        }

        if self.latest_game_state:
            record['game_state'] = game_state_to_dict(self.latest_game_state)

        self.log_file.write(json.dumps(record) + '\n')
        self.log_file.flush()

    def destroy_node(self):
        if self.log_file:
            self.log_file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LoggerNode()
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
