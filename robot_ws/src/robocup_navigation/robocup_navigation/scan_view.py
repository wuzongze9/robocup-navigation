"""Pure laser-scan helpers: filtering, downsampling and rigid transforms.

No ROS imports, so Windows can unit-test the exact rules the robot runs.

The angle of every kept beam is derived from its raw index, never from the
position in the filtered list, so downsampling cannot shift or rescale the
scan.  Only usable beams reach the browser; a display layer must never turn a
missing return into a wall.
"""

from __future__ import annotations

import math

# One display frame is bounded so a 3600-beam lidar cannot inflate the JSON
# payload or the canvas work.  720 points is far more than a 720x720 map needs
# at typical resolution.
MAX_POINTS = 720

# A frame older than this is treated as stale by the backend and refused.
SCAN_MAX_AGE = 1.0

# Below these magnitudes an odometry sample counts as standstill.
STATIONARY_LINEAR = 0.01
STATIONARY_ANGULAR = 0.02


def _finite(value):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def range_points(ranges, angle_min, angle_increment, range_min, range_max,
                 max_points=MAX_POINTS):
    """Return ``(angle, distance)`` pairs for beams that carry information.

    Beams are dropped when the distance is absent, not finite, non-positive,
    or outside ``[range_min, range_max]``.  ``angle_increment`` may be
    negative; each angle is still ``angle_min + index * angle_increment``.
    """
    low = _finite(angle_min)
    step = _finite(angle_increment)
    if low is None or step is None or max_points <= 0:
        return []
    lower = _finite(range_min)
    upper = _finite(range_max)
    lower = 0.0 if lower is None else lower
    upper = math.inf if upper is None else upper
    if lower > upper:
        lower, upper = upper, lower
    points = []
    for index, raw in enumerate(ranges):
        distance = _finite(raw)
        if distance is None or distance <= 0.0:
            continue
        if distance < lower or distance > upper:
            continue
        points.append((low + index * step, distance))
    return downsample(points, max_points)


def downsample(points, max_points=MAX_POINTS):
    """Keep at most ``max_points`` evenly spaced beams, preserving order."""
    if max_points <= 0:
        return []
    points = list(points)
    if len(points) <= max_points:
        return points
    stride = math.ceil(len(points) / max_points)
    return points[::stride][:max_points]


def polar_to_cartesian(points):
    """Convert ``(angle, distance)`` pairs to the laser frame's ``(x, y)``."""
    result = []
    for angle, distance in points:
        result.append((distance * math.cos(angle), distance * math.sin(angle)))
    return result


def transform(points, x=0.0, y=0.0, yaw=0.0):
    """Apply the rigid transform ``T = (x, y, yaw)`` to ``(x, y)`` points.

    ``target = R(yaw) * source + t`` — the same convention as a TF lookup
    from source frame to target frame.
    """
    dx = _finite(x)
    dy = _finite(y)
    angle = _finite(yaw)
    if dx is None or dy is None or angle is None:
        raise ValueError('Transform components must be finite.')
    cosine, sine = math.cos(angle), math.sin(angle)
    return [(cosine * px - sine * py + dx, sine * px + cosine * py + dy)
            for px, py in points]


def rounded(points, digits=3):
    """Round to millimetres for JSON; non-finite points are dropped."""
    result = []
    for px, py in points:
        x, y = float(px), float(py)
        if not (math.isfinite(x) and math.isfinite(y)):
            continue
        result.append([round(x, digits), round(y, digits)])
    return result


def scan_points(ranges, angle_min, angle_increment, range_min, range_max,
                max_points=MAX_POINTS):
    """Full pipeline: usable beams -> laser-frame Cartesian points."""
    return polar_to_cartesian(range_points(ranges, angle_min, angle_increment,
                                           range_min, range_max, max_points))


def is_stationary(velocity):
    """True only for a fresh, finite, near-zero odometry sample."""
    if not isinstance(velocity, dict):
        return False
    try:
        values = [float(velocity[key]) for key in ('x', 'y', 'yaw')]
    except (TypeError, ValueError, KeyError):
        return False
    if not all(math.isfinite(value) for value in values):
        return False
    return (abs(values[0]) < STATIONARY_LINEAR
            and abs(values[1]) < STATIONARY_LINEAR
            and abs(values[2]) < STATIONARY_ANGULAR)
