"""Pure-python 2D geometry for doorway clearance and collision metrics.

Walls are oriented boxes; the robot is represented by its configured
rectangular footprint. Negative clearance means overlap (collision).
"""
from __future__ import annotations

import math


def _rotate(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return (c * x - s * y, s * x + c * y)


def rect_polygon(cx, cy, sx, sy, yaw=0.0):
    """Vertices of an oriented rectangle, counter-clockwise."""
    hx, hy = sx / 2.0, sy / 2.0
    result = []
    for lx, ly in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)):
        dx, dy = _rotate(lx, ly, yaw)
        result.append((cx + dx, cy + dy))
    return result


def box_polygon(box):
    return rect_polygon(
        box['center'][0], box['center'][1],
        box['size'][0], box['size'][1], box.get('yaw', 0.0),
    )


def footprint_polygon(x, y, yaw, half_length=0.525, half_width=0.245):
    return rect_polygon(x, y, 2.0 * half_length, 2.0 * half_width, yaw)


def _axes(poly):
    axes = []
    for i, (x1, y1) in enumerate(poly):
        x2, y2 = poly[(i + 1) % len(poly)]
        ex, ey = x2 - x1, y2 - y1
        length = math.hypot(ex, ey)
        if length > 1e-12:
            axes.append((-ey / length, ex / length))
    return axes


def _project(poly, axis):
    values = [p[0] * axis[0] + p[1] * axis[1] for p in poly]
    return min(values), max(values)


def _point_segment_distance(point, a, b):
    px, py = point
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    if length2 <= 1e-18:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _segment_distance(a, b, c, d):
    return min(
        _point_segment_distance(a, c, d),
        _point_segment_distance(b, c, d),
        _point_segment_distance(c, a, b),
        _point_segment_distance(d, a, b),
    )


def polygon_clearance(poly_a, poly_b):
    """Signed clearance between two convex polygons.

    Returns a negative penetration depth when they overlap, otherwise the
    minimum edge-to-edge distance. Zero means touching.
    """
    for axis in _axes(poly_a) + _axes(poly_b):
        min_a, max_a = _project(poly_a, axis)
        min_b, max_b = _project(poly_b, axis)
        overlap = min(max_a, max_b) - max(min_a, min_b)
        if overlap <= 0.0:
            break
    else:
        # No separating axis: polygons overlap; compute minimum penetration.
        penetration = math.inf
        for axis in _axes(poly_a) + _axes(poly_b):
            min_a, max_a = _project(poly_a, axis)
            min_b, max_b = _project(poly_b, axis)
            penetration = min(
                penetration,
                min(max_a, max_b) - max(min_a, min_b),
            )
        return -penetration

    best = math.inf
    for i in range(len(poly_a)):
        a = poly_a[i]
        b = poly_a[(i + 1) % len(poly_a)]
        for j in range(len(poly_b)):
            c = poly_b[j]
            d = poly_b[(j + 1) % len(poly_b)]
            best = min(best, _segment_distance(a, b, c, d))
    return best


def min_box_clearance(poly, boxes):
    """Minimum signed clearance from polygon to any wall box.

    Returns (clearance, box_name); (inf, None) when there are no boxes.
    """
    best, name = math.inf, None
    for box in boxes:
        value = polygon_clearance(poly, box_polygon(box))
        if value < best:
            best, name = value, box.get('name')
    return best, name


def footprint_circle_clearance(
    x, y, yaw, circle_x, circle_y, radius,
    half_length=0.525, half_width=0.245,
):
    """Signed clearance from an oriented footprint rectangle to a circle.

    Negative clearance means the circle overlaps the robot footprint.
    """
    if (
        radius < 0.0
        or half_length <= 0.0
        or half_width <= 0.0
        or not all(math.isfinite(v) for v in (
            x, y, yaw, circle_x, circle_y, radius,
            half_length, half_width,
        ))
    ):
        raise ValueError("invalid footprint or circle geometry")
    dx, dy = circle_x - x, circle_y - y
    c, s = math.cos(yaw), math.sin(yaw)
    local_x = c * dx + s * dy
    local_y = -s * dx + c * dy
    qx = max(-half_length, min(half_length, local_x))
    qy = max(-half_width, min(half_width, local_y))
    return math.hypot(local_x - qx, local_y - qy) - radius


def point_box_clearance(point, box):
    cx, cy = box['center']
    sx, sy = box['size']
    yaw = box.get('yaw', 0.0)
    dx, dy = point[0] - cx, point[1] - cy
    c, s = math.cos(-yaw), math.sin(-yaw)
    lx = c * dx - s * dy
    ly = s * dx + c * dy
    ox = abs(lx) - sx / 2.0
    oy = abs(ly) - sy / 2.0
    if ox <= 0.0 and oy <= 0.0:
        return max(ox, oy)
    return math.hypot(max(ox, 0.0), max(oy, 0.0))


def path_min_clearance(points, boxes):
    """Minimum signed clearance of path points from wall boxes."""
    best, name = math.inf, None
    for point in points:
        for box in boxes:
            value = point_box_clearance((point[0], point[1]), box)
            if value < best:
                best, name = value, box.get('name')
    return best, name
