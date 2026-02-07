"""Tests for action clamping in policy node."""

import math
import pytest
from amr_game_msgs.msg import ActionCommand
from amr_llm_policy.policy_node import clamp_action


class TestClampAction:
    def test_within_bounds(self):
        cmd = ActionCommand()
        cmd.d_forward_meters = 1.0
        cmd.d_turn_radians = 0.5
        cmd.speed_mps = 0.5
        result = clamp_action(cmd)
        assert result.d_forward_meters == 1.0
        assert result.d_turn_radians == 0.5
        assert result.speed_mps == 0.5

    def test_clamp_forward_max(self):
        cmd = ActionCommand()
        cmd.d_forward_meters = 5.0
        cmd.d_turn_radians = 0.0
        cmd.speed_mps = 0.3
        result = clamp_action(cmd)
        assert result.d_forward_meters == 2.0

    def test_clamp_forward_min(self):
        cmd = ActionCommand()
        cmd.d_forward_meters = -5.0
        cmd.d_turn_radians = 0.0
        cmd.speed_mps = 0.3
        result = clamp_action(cmd)
        assert result.d_forward_meters == -2.0

    def test_clamp_turn_max(self):
        cmd = ActionCommand()
        cmd.d_forward_meters = 0.0
        cmd.d_turn_radians = 5.0
        cmd.speed_mps = 0.3
        result = clamp_action(cmd)
        assert result.d_turn_radians == pytest.approx(math.pi)

    def test_clamp_turn_min(self):
        cmd = ActionCommand()
        cmd.d_forward_meters = 0.0
        cmd.d_turn_radians = -5.0
        cmd.speed_mps = 0.3
        result = clamp_action(cmd)
        assert result.d_turn_radians == pytest.approx(-math.pi)

    def test_clamp_speed_max(self):
        cmd = ActionCommand()
        cmd.d_forward_meters = 0.0
        cmd.d_turn_radians = 0.0
        cmd.speed_mps = 3.0
        result = clamp_action(cmd)
        assert result.speed_mps == 1.0

    def test_clamp_speed_min(self):
        cmd = ActionCommand()
        cmd.d_forward_meters = 0.0
        cmd.d_turn_radians = 0.0
        cmd.speed_mps = -1.0
        result = clamp_action(cmd)
        assert result.speed_mps == 0.0

    def test_all_extremes(self):
        cmd = ActionCommand()
        cmd.d_forward_meters = 100.0
        cmd.d_turn_radians = 100.0
        cmd.speed_mps = 100.0
        result = clamp_action(cmd)
        assert result.d_forward_meters == 2.0
        assert result.d_turn_radians == pytest.approx(math.pi)
        assert result.speed_mps == 1.0
