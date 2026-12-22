"""Pure route, heel and UWB range maths for the first follow-me simulation.

The real robot will fuse UWB, LD06 and OAK-D observations into one target
track. For the first executive/behaviour-tree step this module supplies a
known, repeatable moving target and realistic synthetic UWB blocks so the
navigation and BT plumbing can be tested separately from perception.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass
from typing import Sequence

ANCHOR_IDS = (
    "uwb_head",
    "uwb_fr",
    "uwb_fl",
    "uwb_rr",
    "uwb_rl",
)

ANCHOR_FRAMES = tuple(name + "_link" for name in ANCHOR_IDS)


def normalise_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class Keyframe:
    t_s: float
    x_m: float
    y_m: float
    yaw_rad: float


@dataclass(frozen=True)
class RouteSample:
    x_m: float
    y_m: float
    yaw_rad: float
    speed_mps: float


TARGET_WALK_SPEED_MPS = 1.20
TARGET_ACCEL_MPS2 = 0.20
TARGET_ROUTE_WAIT_S = 4.0
TARGET_ROUTE_FINAL_WAIT_S = 1.5
TARGET_ROUTE_KEYFRAME_DT_S = 0.05


def _line_segment(x0, y0, yaw, length):
    c, s = math.cos(yaw), math.sin(yaw)

    def pose(distance):
        return x0 + distance * c, y0 + distance * s, yaw

    return length, pose


def _arc_segment(x0, y0, yaw, radius, turn):
    """Constant-curvature arc; positive turn is left/CCW, negative right/CW."""
    if radius <= 0.0 or turn == 0.0:
        raise ValueError("arc radius and turn must be non-zero")
    kappa = math.copysign(1.0 / radius, turn)
    length = radius * abs(turn)
    cx = x0 - math.sin(yaw) / kappa
    cy = y0 + math.cos(yaw) / kappa
    vx0, vy0 = x0 - cx, y0 - cy

    def pose(distance):
        angle = kappa * distance
        ca, sa = math.cos(angle), math.sin(angle)
        vx = vx0 * ca - vy0 * sa
        vy = vx0 * sa + vy0 * ca
        return (
            cx + vx,
            cy + vy,
            normalise_angle(yaw + angle),
        )

    return length, pose




def _variable_curvature_segment(x0, y0, yaw0, k0, k1, length, steps=32):
    """Clothoid-like curvature transition from k0 to k1 over length."""
    def pose(distance):
        d = max(0.0, min(length, distance))
        if d <= 1e-12:
            return x0, y0, yaw0
        n = max(1, int(math.ceil(steps * d / length)))
        ds = d / n
        x, y, th = x0, y0, yaw0
        for i in range(n):
            s_mid = (i + 0.5) * ds
            kk = k0 + (k1 - k0) * s_mid / length
            th_mid = th + 0.5 * kk * ds
            x += ds * math.cos(th_mid)
            y += ds * math.sin(th_mid)
            th += kk * ds
        return x, y, normalise_angle(th)
    return length, pose


def _open_room_route():
    """Build a smooth open-room route with varied 90-degree walking turns.

    The person waits beside K9's right-hand side long enough for K9 to reach
    heel, then walks at 1.20 m/s on straights. Four 90-degree turns alternate
    right/left with different radii (1.4 m, 1.0 m, 1.2 m, 0.9 m) and lower
    speed limits so the right-hand heel point stays within K9's drive
    envelope, with 0.20 m/s² acceleration/deceleration transitions and smooth
    clothoid ease-in/ease-out at every arc entry and exit.
    """
    x0 = 0.60
    y0 = 0.55
    x, y, yaw = x0, y0, 0.0
    segments = []

    def add_line(length, speed_limit=TARGET_WALK_SPEED_MPS):
        nonlocal x, y, yaw
        if length <= 0.0:
            raise ValueError("route line length must be positive")
        segment = _line_segment(x, y, yaw, length)
        segments.append((segment[0], segment[1], float(speed_limit)))
        x, y, yaw = segment[1](length)

    def add_arc(radius, turn, speed_limit, ease_length=0.55):
        nonlocal x, y, yaw
        k = math.copysign(1.0 / radius, turn)
        angle = abs(turn)
        ease = min(ease_length, 0.45 * radius * angle)
        arc_segments = []
        if ease <= 1e-6:
            arc_segments.append(_arc_segment(x, y, yaw, radius, turn))
        else:
            entry = _variable_curvature_segment(x, y, yaw, 0.0, k, ease)
            arc_segments.append(entry)
            x1, y1, yaw1 = entry[1](ease)
            remaining = angle - abs(k) * ease
            if remaining > 1e-4:
                middle = _arc_segment(
                    x1, y1, yaw1, radius,
                    math.copysign(remaining, turn),
                )
                arc_segments.append(middle)
                x2, y2, yaw2 = middle[1](middle[0])
            else:
                x2, y2, yaw2 = x1, y1, yaw1
            arc_segments.append(
                _variable_curvature_segment(x2, y2, yaw2, k, 0.0, ease)
            )
        for segment in arc_segments:
            segments.append((segment[0], segment[1], float(speed_limit)))
            x, y, yaw = segment[1](segment[0])

    add_line(5.3)
    add_arc(1.4, -math.pi / 2.0, 0.80)   # 90 deg right, R 1.4
    add_line(1.5)
    add_arc(1.0, math.pi / 2.0, 0.65)    # 90 deg left, R 1.0
    add_line(0.6)
    add_arc(1.2, -math.pi / 2.0, 0.75)   # 90 deg right, R 1.2
    add_line(1.5)
    add_arc(0.9, math.pi / 2.0, 0.65)    # 90 deg left, R 0.9
    add_line(2.0)

    total_length = sum(segment[0] for segment in segments)
    v = TARGET_WALK_SPEED_MPS
    a = TARGET_ACCEL_MPS2

    # Distance grid with per-segment speed limits, then forward/backward
    # acceleration-limited passes for a feasible smooth speed profile.
    ds = 0.025
    max_step = max(1, int(math.ceil(total_length / ds)))
    s_grid = [
        total_length * i / max_step for i in range(max_step + 1)
    ]
    cumulative = []
    cursor = 0.0
    for length, _pose, limit in segments:
        cursor += length
        cumulative.append(cursor)

    def segment_index(distance):
        for idx, edge in enumerate(cumulative):
            if distance <= edge + 1e-12:
                return idx
        return len(segments) - 1

    def speed_limit_at(distance):
        return segments[segment_index(max(0.0, min(total_length, distance)))][2]

    speed = [0.0] * (max_step + 1)
    for i in range(1, max_step + 1):
        step_ds = s_grid[i] - s_grid[i - 1]
        limit = speed_limit_at(0.5 * (s_grid[i] + s_grid[i - 1]))
        speed[i] = min(
            limit,
            math.sqrt(speed[i - 1] ** 2 + 2.0 * a * step_ds),
        )
    speed[-1] = 0.0
    for i in range(max_step - 1, -1, -1):
        step_ds = s_grid[i + 1] - s_grid[i]
        speed[i] = min(
            speed[i],
            math.sqrt(speed[i + 1] ** 2 + 2.0 * a * step_ds),
        )

    times = [0.0]
    elapsed = 0.0
    for i in range(1, max_step + 1):
        step_ds = s_grid[i] - s_grid[i - 1]
        average_speed = 0.5 * (speed[i - 1] + speed[i])
        elapsed += step_ds / max(average_speed, 1e-6)
        times.append(elapsed)
    moving_time = elapsed

    def pose_at(distance):
        remaining = max(0.0, min(total_length, distance))
        for length, pose, _limit in segments:
            if remaining <= length:
                return pose(remaining)
            remaining -= length
        return segments[-1][1](segments[-1][0])

    def distance_at_time(t):
        if t <= 0.0:
            return 0.0
        if t >= moving_time:
            return total_length
        lo, hi = 0, len(times) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if times[mid] <= t:
                lo = mid
            else:
                hi = mid
        span = times[hi] - times[lo]
        if span <= 1e-9:
            return s_grid[hi]
        u = (t - times[lo]) / span
        return s_grid[lo] + (s_grid[hi] - s_grid[lo]) * u

    keys = [
        Keyframe(0.0, x0, y0, 0.0),
        Keyframe(TARGET_ROUTE_WAIT_S, x0, y0, 0.0),
    ]
    steps = max(
        1,
        int(math.ceil(moving_time / TARGET_ROUTE_KEYFRAME_DT_S)),
    )
    for i in range(1, steps + 1):
        offset = moving_time * i / steps
        px, py, pyaw = pose_at(distance_at_time(offset))
        keys.append(Keyframe(
            TARGET_ROUTE_WAIT_S + offset,
            px,
            py,
            pyaw,
        ))
    end_x, end_y, end_yaw = pose_at(total_length)
    keys.append(Keyframe(
        TARGET_ROUTE_WAIT_S + moving_time + TARGET_ROUTE_FINAL_WAIT_S,
        end_x,
        end_y,
        end_yaw,
    ))
    return tuple(keys)


DEFAULT_ROUTE: tuple[Keyframe, ...] = _open_room_route()


class FollowRoute:
    def __init__(self, keyframes: Sequence[Keyframe] = DEFAULT_ROUTE):
        if len(keyframes) < 2:
            raise ValueError("route needs at least two keyframes")
        previous_t = None
        for kf in keyframes:
            values = (kf.t_s, kf.x_m, kf.y_m, kf.yaw_rad)
            if not all(math.isfinite(v) for v in values):
                raise ValueError("route keyframes must be finite")
            if previous_t is not None and kf.t_s <= previous_t:
                raise ValueError("route keyframe times must strictly increase")
            previous_t = kf.t_s
        self.keyframes = tuple(keyframes)

    def sample(self, t_s: float) -> RouteSample:
        if not math.isfinite(t_s):
            raise ValueError("time must be finite")
        kfs = self.keyframes
        if t_s <= kfs[0].t_s:
            return RouteSample(kfs[0].x_m, kfs[0].y_m,
                               kfs[0].yaw_rad, 0.0)
        if t_s >= kfs[-1].t_s:
            return RouteSample(kfs[-1].x_m, kfs[-1].y_m,
                               kfs[-1].yaw_rad, 0.0)
        for a, b in zip(kfs, kfs[1:]):
            if a.t_s <= t_s <= b.t_s:
                dt = b.t_s - a.t_s
                u = (t_s - a.t_s) / dt
                x = a.x_m + (b.x_m - a.x_m) * u
                y = a.y_m + (b.y_m - a.y_m) * u
                yaw = normalise_angle(
                    a.yaw_rad
                    + normalise_angle(b.yaw_rad - a.yaw_rad) * u
                )
                speed = math.hypot(
                    b.x_m - a.x_m, b.y_m - a.y_m
                ) / dt
                return RouteSample(x, y, yaw, speed)
        return RouteSample(kfs[-1].x_m, kfs[-1].y_m,
                           kfs[-1].yaw_rad, 0.0)


def _hard_corner_keyframes(segments=None):
    """Build a polyline route with abrupt 90-degree turns at 0.9 m/s.

    Unlike the default open-room route there are no clothoid or circular
    corner transitions: each segment ends at a sharp corner and the person's
    heading changes by 90 degrees on the next sample. The default sequence has
    two right and two left turns at a steady walking speed to stress sudden
    turns; ``segments`` can be supplied for isolated turn tests.
    """
    if segments is None:
        segments = [
            (4.4, 0.0),                 # east
            (2.5, -math.pi / 2.0),      # hard right 90
            (3.0, 0.0),                 # hard left 90
            (2.0, -math.pi / 2.0),      # hard right 90
            (2.0, 0.0),                 # hard left 90
        ]
    start_x, start_y = 0.60, 0.55
    vmax = 0.90
    accel = TARGET_ACCEL_MPS2
    total = sum(length for length, _ in segments)
    ds = 0.025
    n = max(1, int(math.ceil(total / ds)))
    grid = [total * i / n for i in range(n + 1)]

    def pose_at(distance):
        x, y = start_x, start_y
        remaining = max(0.0, min(total, distance))
        yaw = segments[-1][1]
        for length, heading in segments:
            if remaining <= length:
                yaw = heading
                return x + remaining * math.cos(heading), y + remaining * math.sin(heading), yaw
            x += length * math.cos(heading)
            y += length * math.sin(heading)
            remaining -= length
        return x, y, segments[-1][1]

    speed = [0.0] * (n + 1)
    for i in range(1, n + 1):
        ds_i = grid[i] - grid[i - 1]
        speed[i] = min(vmax, math.sqrt(speed[i - 1] ** 2 + 2.0 * accel * ds_i))
    for i in range(n - 1, -1, -1):
        ds_i = grid[i + 1] - grid[i]
        speed[i] = min(speed[i], math.sqrt(speed[i + 1] ** 2 + 2.0 * accel * ds_i))
    times = [0.0]
    for i in range(1, n + 1):
        ds_i = grid[i] - grid[i - 1]
        avg = max(1e-6, 0.5 * (speed[i - 1] + speed[i]))
        times.append(times[-1] + ds_i / avg)
    moving_time = times[-1]
    # Include exact corner distances so the sharp heading change is explicit.
    corner_distances = []
    acc = 0.0
    for length, _heading in segments[:-1]:
        acc += length
        corner_distances.append(acc)
    corner_times = []
    for dist in corner_distances:
        i = min(n, max(1, int(math.ceil(dist / ds))))
        frac = (dist - grid[i - 1]) / max(1e-9, grid[i] - grid[i - 1])
        corner_times.append(times[i - 1] + frac * (times[i] - times[i - 1]))

    def distance_at_time(t):
        if t <= 0.0:
            return 0.0
        if t >= moving_time:
            return total
        lo, hi = 0, len(times) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if times[mid] <= t:
                lo = mid
            else:
                hi = mid
        span = times[hi] - times[lo]
        if span <= 1e-9:
            return grid[hi]
        u = (t - times[lo]) / span
        return grid[lo] + (grid[hi] - grid[lo]) * u

    keys = [
        Keyframe(0.0, start_x, start_y, 0.0),
        Keyframe(TARGET_ROUTE_WAIT_S, start_x, start_y, 0.0),
    ]
    # Dense sampling preserves the instant velocity-direction change at each
    # corner; yaw steps to the next segment heading on the first moving sample.
    steps = max(1, int(math.ceil(moving_time / TARGET_ROUTE_KEYFRAME_DT_S)))
    for i in range(1, steps + 1):
        t_move = moving_time * i / steps
        px, py, pyaw = pose_at(distance_at_time(t_move))
        keys.append(Keyframe(TARGET_ROUTE_WAIT_S + t_move, px, py, pyaw))
    ex, ey, eyaw = pose_at(total)
    keys.append(Keyframe(TARGET_ROUTE_WAIT_S + moving_time + TARGET_ROUTE_FINAL_WAIT_S, ex, ey, eyaw))
    return tuple(keys)


def _in_place_turn_route(
    turn_rad: float,
    *,
    start_wait_s: float = 6.0,
    turn_duration_s: float = 0.4,
    final_wait_s: float = 8.0,
):
    """Stand at the initial spot, turn in place by turn_rad, then wait.

    Used to exercise the following TURN_LEFT/RIGHT around-target arc while the
    target rotates in place from its right-hand heel pose.
    """
    x0, y0 = 0.60, 0.55
    keys = [
        Keyframe(0.0, x0, y0, 0.0),
        Keyframe(start_wait_s, x0, y0, 0.0),
    ]
    steps = max(1, int(math.ceil(turn_duration_s / TARGET_ROUTE_KEYFRAME_DT_S)))
    for i in range(1, steps + 1):
        u = i / steps
        keys.append(Keyframe(
            start_wait_s + turn_duration_s * u,
            x0,
            y0,
            normalise_angle(turn_rad * u),
        ))
    keys.append(Keyframe(
        start_wait_s + turn_duration_s + final_wait_s,
        x0,
        y0,
        normalise_angle(turn_rad),
    ))
    return tuple(keys)



def _straight_route(
    *,
    accel_mps2: float,
    max_speed_mps: float,
    cruise_s: float,
    final_wait_s: float = 4.0,
    wait_s: float = TARGET_ROUTE_WAIT_S,
    start_x: float = 0.60,
    start_y: float = 0.55,
) -> tuple[Keyframe, ...]:
    """Straight east walk with a smooth ramp and an abrupt stop at the end."""
    x0, y0 = float(start_x), float(start_y)
    rise_s = max_speed_mps / accel_mps2
    rise_distance = 0.5 * accel_mps2 * rise_s * rise_s
    moving_s = rise_s + cruise_s
    end_x = x0 + rise_distance + max_speed_mps * cruise_s
    keys = [
        Keyframe(0.0, x0, y0, 0.0),
        Keyframe(wait_s, x0, y0, 0.0),
    ]
    steps = max(1, int(math.ceil(moving_s / TARGET_ROUTE_KEYFRAME_DT_S)))
    for i in range(1, steps + 1):
        t = min(moving_s, i * TARGET_ROUTE_KEYFRAME_DT_S)
        if i == steps:
            t = moving_s
        if t <= rise_s:
            distance = 0.5 * accel_mps2 * t * t
        else:
            distance = (
                rise_distance + max_speed_mps * (t - rise_s)
            )
        keys.append(Keyframe(wait_s + t, x0 + distance, y0, 0.0))
    keys.append(Keyframe(wait_s + moving_s + final_wait_s,
                         end_x, y0, 0.0))
    return tuple(keys)


def _person_stop_route():
    """Walk at ~1.1 m/s then stop abruptly after 1.5 s at walking speed."""
    return _straight_route(
        accel_mps2=TARGET_ACCEL_MPS2,
        max_speed_mps=1.10,
        cruise_s=1.50,
        final_wait_s=4.0,
        start_x=0.0,
        start_y=0.75,
    )


def _straight_walk_route():
    """Keep walking straight long enough for an OAK obstacle encounter."""
    return _straight_route(
        accel_mps2=TARGET_ACCEL_MPS2,
        max_speed_mps=1.00,
        cruise_s=8.00,
        final_wait_s=1.5,
        start_x=0.0,
        start_y=0.75,
    )

def route_for_name(name: str = "open_room") -> FollowRoute:
    """Return a named ground-truth follow route."""
    key = str(name or "open_room").strip().lower()
    if key in ("open_room", "default"):
        return FollowRoute()
    if key in ("hard_corners", "hard_turns", "sharp"):
        return FollowRoute(_hard_corner_keyframes())
    if key in ("hard_right", "hard_right_turn"):
        return FollowRoute(_hard_corner_keyframes([
            (4.4, 0.0), (3.0, -math.pi / 2.0),
        ]))
    if key in ("hard_left", "hard_left_turn"):
        return FollowRoute(_hard_corner_keyframes([
            (4.4, 0.0), (3.0, math.pi / 2.0),
        ]))
    if key in ("turn_left_standing", "turn_left_in_place"):
        return FollowRoute(_in_place_turn_route(math.pi / 2.0))
    if key in ("turn_right_standing", "turn_right_in_place"):
        return FollowRoute(_in_place_turn_route(-math.pi / 2.0))
    if key in ("person_stop", "sudden_stop"):
        return FollowRoute(_person_stop_route())
    if key in ("straight_walk", "straight"):
        return FollowRoute(_straight_walk_route())
    raise ValueError(f"unknown follow route: {name!r}")


def heel_pose(
    target_x: float,
    target_y: float,
    target_yaw: float,
    *,
    right_offset_m: float = 0.55,
    forward_offset_m: float = 0.056,
) -> tuple[float, float, float]:
    """Return the pose on the person's right-hand side in odom.

    ``forward_offset_m`` is signed along the person's heading; the default
    0.056 m places the person at x = -0.056 m in K9 base_link when aligned,
    between base_link (0) and the LD06 (-0.112 m).
    """
    if not all(math.isfinite(v) for v in (
        target_x, target_y, target_yaw, right_offset_m, forward_offset_m
    )):
        raise ValueError("heel_pose requires finite inputs")
    if right_offset_m < 0.0:
        raise ValueError("right_offset_m must be non-negative")
    c, s = math.cos(target_yaw), math.sin(target_yaw)
    x = target_x + forward_offset_m * c + right_offset_m * s
    y = target_y + forward_offset_m * s - right_offset_m * c
    return x, y, normalise_angle(target_yaw)


def world_to_base(
    target_x: float,
    target_y: float,
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
) -> tuple[float, float]:
    """Transform a target point from odom into the robot's base_link frame."""
    dx = target_x - robot_x
    dy = target_y - robot_y
    c, s = math.cos(robot_yaw), math.sin(robot_yaw)
    return c * dx + s * dy, -s * dx + c * dy


def synthetic_ranges(
    target_base_x: float,
    target_base_y: float,
    anchors_base: Sequence[Sequence[float]],
    *,
    tag_height_m: float = 0.65,
    sigma_m: float = 0.0,
    rng: random.Random | None = None,
    max_range_m: float = 12.0,
) -> list[float]:
    """Generate one UwbRanges payload from anchor positions in base_link.

    Coordinates match k9_tracker_pkg's fixed-height solver: anchor positions
    come from base_link -> uwb_*_link and the tag is at base_link z =
    tag_height_m. Missing/out-of-range returns are NaN, never zero.
    """
    if not math.isfinite(target_base_x) or not math.isfinite(target_base_y):
        raise ValueError("target position must be finite")
    if not math.isfinite(tag_height_m) or sigma_m < 0.0:
        raise ValueError("invalid tag height or noise sigma")
    if max_range_m <= 0.0 or not math.isfinite(max_range_m):
        raise ValueError("max range must be finite and positive")
    target = (target_base_x, target_base_y, tag_height_m)
    ranges: list[float] = []
    for anchor in anchors_base:
        if len(anchor) != 3 or not all(
            math.isfinite(float(v)) for v in anchor
        ):
            ranges.append(math.nan)
            continue
        ax, ay, az = (float(v) for v in anchor)
        r = math.sqrt(
            (ax - target[0]) ** 2
            + (ay - target[1]) ** 2
            + (az - target[2]) ** 2
        )
        if r > max_range_m:
            ranges.append(math.nan)
            continue
        if rng is not None and sigma_m > 0.0:
            r += rng.gauss(0.0, sigma_m)
        ranges.append(r if r > 0.0 else math.nan)
    return ranges
