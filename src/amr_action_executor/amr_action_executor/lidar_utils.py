"""Lidar processing utilities for obstacle detection and histogram binning."""

import math
from typing import List


def bin_lidar(ranges: List[float], num_bins: int = 36) -> List[float]:
    """Bin lidar scan into a fixed-size histogram.

    Divides the full scan into num_bins angular sectors and returns
    the minimum range in each sector.

    Args:
        ranges: Raw lidar range values.
        num_bins: Number of angular bins (default 36 = 10 deg each).

    Returns:
        List of minimum ranges per bin. Inf if no valid readings in bin.
    """
    if not ranges:
        return [float('inf')] * num_bins

    n = len(ranges)
    bin_size = n / num_bins
    histogram = []

    for i in range(num_bins):
        start = int(i * bin_size)
        end = int((i + 1) * bin_size)
        sector = ranges[start:end]
        valid = [r for r in sector if math.isfinite(r) and r > 0.0]
        histogram.append(min(valid) if valid else float('inf'))

    return histogram


def check_forward_clearance(ranges: List[float], angle_width_rad: float = 0.5,
                            min_distance: float = 0.3) -> bool:
    """Check if the forward path is clear of obstacles.

    Args:
        ranges: Raw lidar range values (assumed -pi to pi).
        angle_width_rad: Half-width of the forward cone to check.
        min_distance: Minimum safe distance in meters.

    Returns:
        True if path is clear, False if obstacle detected.
    """
    if not ranges:
        return True

    n = len(ranges)
    angle_per_sample = 2 * math.pi / n
    half_width_samples = int(angle_width_rad / angle_per_sample)

    # Forward is at index 0 (center of scan) or n//2 depending on convention
    # With scan from -pi to pi, forward (0 rad) is at index n//2
    center = n // 2
    start = max(0, center - half_width_samples)
    end = min(n, center + half_width_samples)

    for i in range(start, end):
        r = ranges[i]
        if math.isfinite(r) and 0.0 < r < min_distance:
            return False

    return True
