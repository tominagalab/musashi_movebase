from dataclasses import dataclass
import math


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
    """Return bounded motor-axis RPM using each wheel's configured direction."""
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


def body_velocity(motor_rpms, wheels):
    """Estimate body velocity using the same motor polarity as the commands."""
    if len(motor_rpms) != 3 or len(wheels) != 3:
        raise ValueError('Three motor velocities and wheels are required')
    if not all(math.isfinite(rpm) for rpm in motor_rpms):
        raise ValueError('Motor velocities must be finite')

    rows = []
    speeds = []
    for rpm, wheel in zip(motor_rpms, wheels):
        dx = math.cos(wheel.drive_angle)
        dy = math.sin(wheel.drive_angle)
        rows.append((dx, dy, wheel.x * dy - wheel.y * dx))
        speeds.append(
            rpm * wheel.direction * wheel.radius * (2.0 * math.pi / 60.0) /
            (wheel.gearhead_ratio * wheel.belt_ratio))

    def cross(a, b):
        return (a[1] * b[2] - a[2] * b[1],
                a[2] * b[0] - a[0] * b[2],
                a[0] * b[1] - a[1] * b[0])

    cofactors = (cross(rows[1], rows[2]), cross(rows[2], rows[0]),
                 cross(rows[0], rows[1]))
    determinant = sum(a * b for a, b in zip(rows[0], cofactors[0]))
    scale = math.prod(math.hypot(*row) for row in rows)
    if not math.isfinite(determinant) or scale == 0.0 or abs(determinant) <= 1e-8 * scale:
        raise ValueError('Wheel geometry cannot determine three body velocities')
    result = tuple(
        sum(speed * cofactor[axis] for speed, cofactor in zip(speeds, cofactors)) /
        determinant
        for axis in range(3)
    )
    if not all(math.isfinite(value) for value in result):
        raise ValueError('Estimated body velocity is not finite')
    return result
