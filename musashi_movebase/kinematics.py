import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Wheel:
    namespace: str
    x: float
    y: float
    drive_angle: float
    radius: float
    gearhead_ratio: float
    belt_ratio: float
    direction: int
    max_motor_rpm: int


def wheel_commands(vx, vy, wz, wheels, max_linear, max_angular):
    """Return bounded motor-axis RPM, scaling all wheels together if necessary."""
    linear_speed = math.hypot(vx, vy)
    if linear_speed > max_linear:
        vx *= max_linear / linear_speed
        vy *= max_linear / linear_speed
    wz = max(-max_angular, min(max_angular, wz))
    rpms = []
    for wheel in wheels:
        dx = math.cos(wheel.drive_angle)
        dy = math.sin(wheel.drive_angle)
        speed = dx * (vx - wz * wheel.y) + dy * (vy + wz * wheel.x)
        rpm = (speed / wheel.radius * (60.0 / (2.0 * math.pi)) *
               wheel.gearhead_ratio * wheel.belt_ratio)
        rpms.append(rpm * wheel.direction)
    scale = max([1.0] + [abs(rpm) / wheel.max_motor_rpm
                         for rpm, wheel in zip(rpms, wheels)])
    return [round(rpm / scale) for rpm in rpms]
