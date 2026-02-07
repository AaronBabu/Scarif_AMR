"""Policy node for AMR Game.

Subscribes to observations, runs a policy adapter, and publishes actions.
"""

import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

from amr_game_msgs.msg import ActionCommand, ObservationState


def clamp_action(cmd: ActionCommand) -> ActionCommand:
    """Clamp action values to safe ranges."""
    cmd.d_forward_meters = max(-2.0, min(2.0, cmd.d_forward_meters))
    cmd.d_turn_radians = max(-math.pi, min(math.pi, cmd.d_turn_radians))
    cmd.speed_mps = max(0.0, min(1.0, cmd.speed_mps))
    return cmd


class PolicyNode(Node):
    """Runs a configurable policy and publishes actions."""

    def __init__(self):
        super().__init__('policy_node')

        self.declare_parameter('policy_type', 'heuristic')
        self.declare_parameter('policy_rate', 1.0)
        self.declare_parameter('openai_api_key', '')
        self.declare_parameter('openai_model', 'gpt-4o-mini')

        policy_type = self.get_parameter('policy_type').value
        rate = self.get_parameter('policy_rate').value

        # Load adapter
        self.adapter = None
        if policy_type == 'heuristic':
            from amr_llm_policy.adapters import heuristic_policy
            self.adapter = heuristic_policy
        elif policy_type == 'mock_llm':
            from amr_llm_policy.adapters import mock_llm_policy
            self.adapter = mock_llm_policy
        elif policy_type == 'external_llm':
            from amr_llm_policy.adapters import external_llm_policy
            self.adapter = external_llm_policy
        else:
            self.get_logger().error(f'Unknown policy_type: {policy_type}')
            raise ValueError(f'Unknown policy_type: {policy_type}')

        self.get_logger().info(f'Policy adapter: {policy_type}')

        # State
        self.latest_obs = None
        self.executor_idle = True

        # Subscribers
        self.sub_obs = self.create_subscription(
            ObservationState, '/observation', self.obs_callback, 10)
        self.sub_result = self.create_subscription(
            Bool, '/executor/result', self.result_callback, 10)

        # Publishers
        self.pub_action = self.create_publisher(
            ActionCommand, '/policy/action', 10)

        # Policy timer
        self.timer = self.create_timer(1.0 / rate, self.policy_tick)

    def obs_callback(self, msg: ObservationState):
        self.latest_obs = msg
        # After receiving an observation from executor, we know it's idle
        self.executor_idle = True

    def result_callback(self, msg: Bool):
        self.executor_idle = True

    def policy_tick(self):
        if self.latest_obs is None:
            return

        if not self.executor_idle:
            return

        try:
            policy_type = self.get_parameter('policy_type').value
            if policy_type == 'external_llm':
                api_key = self.get_parameter('openai_api_key').value
                model = self.get_parameter('openai_model').value
                cmd = self.adapter.compute_action(
                    self.latest_obs, api_key=api_key, model=model)
            else:
                cmd = self.adapter.compute_action(self.latest_obs)
        except Exception as e:
            self.get_logger().error(f'Policy error: {e}')
            return

        cmd = clamp_action(cmd)
        self.pub_action.publish(cmd)
        self.executor_idle = False

        self.get_logger().info(
            f'Action: fwd={cmd.d_forward_meters:.2f}m '
            f'turn={cmd.d_turn_radians:.2f}rad '
            f'speed={cmd.speed_mps:.2f}m/s reason="{cmd.reason}"')


def main(args=None):
    rclpy.init(args=args)
    node = PolicyNode()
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
