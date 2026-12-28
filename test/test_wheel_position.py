import math
import os
from contextlib import contextmanager
from pathlib import Path

import pytest
import rclpy

from musashi_movebase.kinematics import wheel_commands
from musashi_movebase.movebase_node import MoveBase


CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'movebase.yaml'


@contextmanager
def configured_node(tmp_path, text):
    config = tmp_path / 'movebase.yaml'
    config.write_text(text, encoding='utf-8')
    rclpy.init(args=[
        '--ros-args', '--params-file', str(config),
        '-r', f'/musashi_movebase/enable:=/wheel_position_test_{os.getpid()}/enable',
    ])
    node = None
    try:
        node = MoveBase()
        yield node
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


def test_configured_geometry_and_commands(tmp_path):
    with configured_node(tmp_path, CONFIG.read_text(encoding='utf-8')) as node:
        expected = [
            (0.1, 0.2 * math.sqrt(3) / 2, 5 * math.pi / 6),
            (0.1, -0.2 * math.sqrt(3) / 2, math.pi / 6),
            (-0.2, 0.0, -math.pi / 2),
        ]
        assert not node._confirmed
        for wheel, (x, y, drive_angle) in zip(node._wheels, expected):
            assert (wheel.x, wheel.y, wheel.drive_angle) == pytest.approx((x, y, drive_angle))
            assert wheel.radius == pytest.approx(0.0575)
        for command, expected_rpm in [
            ((0.1, 0.0, 0.0), [-374, 374, 0]),
            ((0.0, 0.1, 0.0), [216, 216, -432]),
            ((0.0, 0.0, 0.1), [86, 86, 86]),
        ]:
            assert wheel_commands(*command, node._wheels, 3.0, 2 * math.pi) == \
                pytest.approx(expected_rpm, abs=1)


@pytest.mark.parametrize(
    ('old', 'new', 'error'),
    [
        ('position_radius: 0.2', 'position_radius: -0.1', 'position_radius'),
        ('position_radius: 0.2', 'position_radius: .nan', 'position_radius'),
        ('position_angle: 1.0471975511965976', 'position_angle: .inf', 'position_angle'),
        ('        position_radius: 0.2\n', '', 'position_radius'),
        ('        position_angle: 1.0471975511965976\n', '', 'position_angle'),
        ('position_radius: 0.2', 'x: 0.0\n        position_radius: 0.2', 'no longer supported'),
        ('position_radius: 0.2', 'y: 0.0\n        position_radius: 0.2', 'no longer supported'),
    ],
)
def test_invalid_missing_or_legacy_position_fails_startup(tmp_path, old, new, error):
    text = CONFIG.read_text(encoding='utf-8').replace(old, new, 1)
    with pytest.raises(ValueError, match=error):
        with configured_node(tmp_path, text):
            pass


def test_zero_radius_is_valid(tmp_path):
    text = CONFIG.read_text(encoding='utf-8').replace('position_radius: 0.2', 'position_radius: 0.0', 1)
    with configured_node(tmp_path, text) as node:
        assert node._wheels[0].x == 0.0
        assert node._wheels[0].y == 0.0
