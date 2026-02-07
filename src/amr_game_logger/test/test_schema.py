"""Tests for schema validation."""

import pytest
from amr_game_logger.schema import validate_step_record


class TestValidateStepRecord:
    def test_valid_record(self):
        record = {
            'step': 1,
            'timestamp': 1234.5,
            'observation': {'pose': {'x': 0, 'y': 0}},
            'action': {'d_forward_meters': 0.5},
            'result': {'collision': False},
        }
        assert validate_step_record(record) is True

    def test_missing_step(self):
        record = {
            'timestamp': 1234.5,
            'observation': {},
            'action': {},
            'result': {},
        }
        assert validate_step_record(record) is False

    def test_missing_observation(self):
        record = {
            'step': 1,
            'timestamp': 1234.5,
            'action': {},
            'result': {},
        }
        assert validate_step_record(record) is False

    def test_missing_action(self):
        record = {
            'step': 1,
            'timestamp': 1234.5,
            'observation': {},
            'result': {},
        }
        assert validate_step_record(record) is False

    def test_missing_result(self):
        record = {
            'step': 1,
            'timestamp': 1234.5,
            'observation': {},
            'action': {},
        }
        assert validate_step_record(record) is False

    def test_empty_dict(self):
        assert validate_step_record({}) is False

    def test_extra_fields_ok(self):
        record = {
            'step': 1,
            'timestamp': 1234.5,
            'observation': {},
            'action': {},
            'result': {},
            'extra': 'data',
        }
        assert validate_step_record(record) is True
