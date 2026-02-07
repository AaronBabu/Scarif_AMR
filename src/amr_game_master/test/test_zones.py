"""Tests for zone definitions."""

import pytest
from amr_game_master.zones import (
    ZONES, PICKUP_ZONES, DROPOFF_ZONES, ZONE_RADIUS,
)


class TestZones:
    def test_all_zones_defined(self):
        expected = {'START', 'PICKUP_A', 'PICKUP_B',
                    'DROPOFF_1', 'DROPOFF_2', 'CHARGER'}
        assert set(ZONES.keys()) == expected

    def test_zone_coordinates_are_tuples(self):
        for name, coord in ZONES.items():
            assert isinstance(coord, tuple), f'{name} is not a tuple'
            assert len(coord) == 2, f'{name} does not have 2 elements'

    def test_pickup_zones_exist(self):
        for z in PICKUP_ZONES:
            assert z in ZONES

    def test_dropoff_zones_exist(self):
        for z in DROPOFF_ZONES:
            assert z in ZONES

    def test_zone_radius_positive(self):
        assert ZONE_RADIUS > 0

    def test_start_at_origin(self):
        assert ZONES['START'] == (0.0, 0.0)

    def test_charger_position(self):
        assert ZONES['CHARGER'] == (0.0, -3.0)
