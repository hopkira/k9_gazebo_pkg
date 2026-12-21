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


DEFAULT_ROUTE: tuple[Keyframe, ...] = (
    # Stand 0.70 m ahead of K9, wait, walk through a 2.4 m wide corridor,
    # stop, turn right in place, walk 0.50 m and stop again.
    Keyframe(0.0, 0.70, 0.0, 0.0),
    Keyframe(1.0, 0.70, 0.0, 0.0),
    Keyframe(9.0, 1.90, 0.0, 0.0),
    Keyframe(10.5, 1.90, 0.0, 0.0),
    Keyframe(12.5, 1.90, 0.0, -math.pi / 2.0),
    Keyframe(15.833333333, 1.90, -0.50, -math.pi / 2.0),
    Keyframe(17.0, 1.90, -0.50, -math.pi / 2.0),
)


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


def heel_pose(
    target_x: float,
    target_y: float,
    target_yaw: float,
    *,
    right_offset_m: float = 0.55,
    trailing_offset_m: float = 0.15,
) -> tuple[float, float, float]:
    """Return the pose on the person's right-hand side in odom."""
    if not all(math.isfinite(v) for v in (
        target_x, target_y, target_yaw, right_offset_m, trailing_offset_m
    )):
        raise ValueError("heel_pose requires finite inputs")
    if right_offset_m < 0.0 or trailing_offset_m < 0.0:
        raise ValueError("heel offsets must be non-negative")
    c, s = math.cos(target_yaw), math.sin(target_yaw)
    x = target_x - trailing_offset_m * c + right_offset_m * s
    y = target_y - trailing_offset_m * s - right_offset_m * c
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
