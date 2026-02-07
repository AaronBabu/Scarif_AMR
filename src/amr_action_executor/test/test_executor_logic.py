"""Tests for executor helper functions."""

import math
import pytest
from unittest.mock import MagicMock
from geometry_msgs.msg import Quaternion

# Test the helper functions directly
import sys
import os

# Import the functions we want to test
from amr_action_executor.executor_node import (
    yaw_from_quaternion, normalize_angle,
)


class TestYawFromQuaternion:
    def test_identity(self):
        q = Quaternion()
        q.w = 1.0
        q.x = 0.0
        q.y = 0.0
        q.z = 0.0
        assert yaw_from_quaternion(q) == pytest.approx(0.0, abs=1e-6)

    def test_90_degrees(self):
        q = Quaternion()
        q.w = 0.7071068
        q.x = 0.0
        q.y = 0.0
        q.z = 0.7071068
        assert yaw_from_quaternion(q) == pytest.approx(math.pi / 2, abs=1e-4)

    def test_180_degrees(self):
        q = Quaternion()
        q.w = 0.0
        q.x = 0.0
        q.y = 0.0
        q.z = 1.0
        assert abs(yaw_from_quaternion(q)) == pytest.approx(math.pi, abs=1e-4)

    def test_negative_90(self):
        q = Quaternion()
        q.w = 0.7071068
        q.x = 0.0
        q.y = 0.0
        q.z = -0.7071068
        assert yaw_from_quaternion(q) == pytest.approx(-math.pi / 2, abs=1e-4)


class TestNormalizeAngle:
    def test_zero(self):
        assert normalize_angle(0.0) == pytest.approx(0.0)

    def test_pi(self):
        assert normalize_angle(math.pi) == pytest.approx(math.pi)

    def test_over_pi(self):
        assert normalize_angle(3 * math.pi) == pytest.approx(math.pi, abs=1e-6)

    def test_under_negative_pi(self):
        assert normalize_angle(-3 * math.pi) == pytest.approx(-math.pi, abs=1e-6)

    def test_two_pi(self):
        assert normalize_angle(2 * math.pi) == pytest.approx(0.0, abs=1e-6)

    def test_negative_two_pi(self):
        assert normalize_angle(-2 * math.pi) == pytest.approx(0.0, abs=1e-6)

    def test_small_positive(self):
        assert normalize_angle(0.5) == pytest.approx(0.5)

    def test_small_negative(self):
        assert normalize_angle(-0.5) == pytest.approx(-0.5)
