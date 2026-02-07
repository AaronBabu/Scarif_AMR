"""Mock LLM policy adapter: returns fixed safe actions."""

from amr_game_msgs.msg import ActionCommand, ObservationState


def compute_action(obs: ObservationState) -> ActionCommand:
    """Return a fixed safe forward action."""
    cmd = ActionCommand()
    cmd.d_forward_meters = 0.5
    cmd.d_turn_radians = 0.0
    cmd.speed_mps = 0.3
    cmd.reason = 'safe forward'
    return cmd
