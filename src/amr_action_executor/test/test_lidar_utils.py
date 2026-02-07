"""Tests for lidar_utils module."""

import math
import pytest
from amr_action_executor.lidar_utils import bin_lidar, check_forward_clearance


class TestBinLidar:
    def test_empty_ranges(self):
        result = bin_lidar([], 36)
        assert len(result) == 36
        assert all(r == float('inf') for r in result)

    def test_uniform_ranges(self):
        ranges = [2.0] * 360
        result = bin_lidar(ranges, 36)
        assert len(result) == 36
        assert all(r == 2.0 for r in result)

    def test_min_per_bin(self):
        ranges = [5.0] * 360
        # Put a close reading in the first bin
        ranges[0] = 0.5
        result = bin_lidar(ranges, 36)
        assert result[0] == 0.5
        assert result[1] == 5.0

    def test_nan_and_inf_filtered(self):
        ranges = [float('nan'), float('inf'), 3.0, 0.0, 2.0] * 72
        result = bin_lidar(ranges, 36)
        assert len(result) == 36
        for r in result:
            assert math.isfinite(r)

    def test_custom_bins(self):
        ranges = [1.0] * 100
        result = bin_lidar(ranges, 10)
        assert len(result) == 10
        assert all(r == 1.0 for r in result)


class TestCheckForwardClearance:
    def test_clear_path(self):
        ranges = [5.0] * 360
        assert check_forward_clearance(ranges) is True

    def test_obstacle_ahead(self):
        ranges = [5.0] * 360
        # Place obstacle in forward direction (center of scan)
        center = 180
        for i in range(center - 10, center + 10):
            ranges[i] = 0.2
        assert check_forward_clearance(ranges) is False

    def test_obstacle_behind_ok(self):
        ranges = [5.0] * 360
        # Place obstacle behind (index 0 = -pi)
        for i in range(10):
            ranges[i] = 0.1
        assert check_forward_clearance(ranges) is True

    def test_empty_ranges(self):
        assert check_forward_clearance([]) is True

    def test_custom_distance(self):
        ranges = [0.4] * 360
        # 0.4 > 0.3 so path is clear
        assert check_forward_clearance(ranges, min_distance=0.3) is True
        # 0.4 < 0.5 so obstacle is too close
        assert check_forward_clearance(ranges, min_distance=0.5) is False
