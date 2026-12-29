import math

import pytest

from musashi_movebase.kinematics import Wheel, wheel_commands


def wheels():
    return [
        Wheel('/left', -0.3 * math.sqrt(3) / 2, 0.15, -2 * math.pi / 3, 0.1, 26, 1, 1, 8000),
        Wheel('/right', 0.3 * math.sqrt(3) / 2, 0.15, 2 * math.pi / 3, 0.1, 26, 1, 1, 8000),
        Wheel('/rear', 0.0, -0.3, 0.0, 0.1, 26, 1, 1, 8000),
    ]


def test_translation_rotation_and_direction():
    motors = wheels()
    forward = wheel_commands(0.1, 0, 0, motors, 3, 2 * math.pi)
    assert forward[0] == forward[1] < 0
    assert forward[2] == pytest.approx(-2 * forward[0], abs=1)
    rotation = wheel_commands(0, 0, 0.1, motors, 3, 2 * math.pi)
    assert rotation[0] == rotation[1] == rotation[2] > 0
    reversed_rear = list(motors)
    reversed_rear[2] = Wheel('/rear', 0, -0.3, 0, 0.1, 26, 1, -1, 8000)
    assert wheel_commands(0, 0, 0.1, reversed_rear, 3, 2 * math.pi)[2] == -rotation[2]


def test_velocity_and_motor_limits_preserve_wheel_ratio():
    motors = wheels()
    assert wheel_commands(6, 0, 0, motors, 3, 2 * math.pi) == \
        wheel_commands(3, 0, 0, motors, 3, 2 * math.pi)
    assert wheel_commands(0, 0, 20, motors, 3, 2 * math.pi) == \
        wheel_commands(0, 0, 2 * math.pi, motors, 3, 2 * math.pi)
    low_limits = [Wheel(w.namespace, w.x, w.y, w.drive_angle, w.radius,
                        w.gearhead_ratio, w.belt_ratio, w.direction, 100) for w in motors]
    raw = wheel_commands(0.1, 0.03, 0.05, motors, 3, 2 * math.pi)
    limited = wheel_commands(0.1, 0.03, 0.05, low_limits, 3, 2 * math.pi)
    assert max(map(abs, limited)) == 100
    scale = 100 / max(map(abs, raw))
    for actual, original in zip(limited, raw):
        assert actual == pytest.approx(original * scale, abs=1)


def test_independent_transmission_ratios_and_motor_limit():
    motors = [
        Wheel('/left', 0, 0, 0, 0.1, 6, 2, 1, 100),
        Wheel('/right', 0, 0, 0, 0.1, 6, 0.5, 1, 100),
        Wheel('/rear', 0, 0, 0, 0.1, 3, 2, -1, 100),
    ]
    one_wheel_rpm = 2 * math.pi * 0.1 / 60
    assert wheel_commands(one_wheel_rpm, 0, 0, motors, 3, 2 * math.pi) == [12, 3, -6]
    assert wheel_commands(10 * one_wheel_rpm, 0, 0, motors, 3, 2 * math.pi) == \
        [100, 25, -50]
