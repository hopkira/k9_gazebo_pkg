"""Survey-calibrated UWB range simulator for K9 follow-me testing.

The model is derived from ``survey_006`` captured on the production K9:
five responders ranged a right-pocket tag at 1 m and 2 m person-floor marks
around all eight robot-relative bearings, with the person facing the same
direction as K9.  It reproduces the measured, repeatable range errors rather
than adding independent zero-mean Gaussian noise:

* responder-specific mean range-error field indexed by person bearing/radius;
* 1 cm quantisation;
* per-responder correlated drift plus white noise;
* positive multipath/NLOS outliers at the observed responder rates;
* missing blocks as NaN at the observed responder rates;
* right-pocket tag offset from the person's standing point.

The survey only sampled 1 m and 2 m floor radii.  Radii below 1 m reuse the
1 m error field and radii above 2 m reuse the 2 m field until near-field data
is captured.  The field assumes the person is facing roughly the same way as
K9, which is the expected following posture; the tag position itself still
rotates correctly with any relative person heading.
"""
from __future__ import annotations

import math
import random
from typing import Sequence

RESPONDER_IDS = (
    "uwb_head",
    "uwb_fr",
    "uwb_fl",
    "uwb_rr",
    "uwb_rl",
)

SURVEY_BEARINGS_DEG = (0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0)
SURVEY_RADII_M = (1.0, 2.0)

# Mean measured-minus-true range error (m) at each survey radius/bearing.
# Ordering inside each bearing tuple follows RESPONDER_IDS.
SURVEY_MEAN_ERROR_M = {
    1.0: (
        (-0.088, 0.071, 0.375, 0.194, 0.516),   # 0 deg
        (0.031, 0.046, -0.118, 0.314, 0.295),   # 45 deg
        (0.125, 0.345, 0.041, 0.050, 0.126),    # 90 deg
        (0.100, 0.189, -0.004, 0.100, -0.062),  # 135 deg
        (0.059, 0.134, -0.003, 0.103, 0.088),   # 180 deg
        (-0.070, 0.078, 0.269, 0.046, 0.214),   # 225 deg
        (-0.221, 0.185, 0.038, 0.236, 0.158),   # 270 deg
        (0.333, 0.334, 0.556, 0.313, 0.411),    # 315 deg
    ),
    2.0: (
        (0.093, 0.100, 0.164, 0.233, 0.279),    # 0 deg
        (-0.046, -0.035, -0.004, 0.063, 0.168), # 45 deg
        (0.354, 0.188, 0.054, 0.039, -0.027),   # 90 deg
        (0.097, 0.159, 0.057, 0.074, 0.220),    # 135 deg
        (0.005, 0.034, 0.128, -0.051, -0.098),  # 180 deg
        (-0.089, 0.027, -0.044, 0.040, 0.221),  # 225 deg
        (0.170, 0.224, 0.102, 0.286, 0.621),    # 270 deg
        (0.353, 0.296, 0.587, 0.248, 0.346),    # 315 deg
    ),
}

# Median within-point standard deviation of raw-minus-true residual (m).
NOISE_SIGMA_M = (0.033, 0.037, 0.027, 0.033, 0.064)

# Fraction of blocks missing/NaN over the full survey bag.
MISSING_PROBABILITY = (0.0015, 0.0030, 0.0013, 0.0023, 0.0100)

# Positive multipath/NLOS outlier tail per responder.
OUTLIER_PROBABILITY = (0.025, 0.030, 0.015, 0.020, 0.045)
OUTLIER_MEAN_M = (0.12, 0.18, 0.10, 0.14, 0.16)
OUTLIER_MAX_M = (0.80, 1.50, 0.50, 0.60, 0.80)

# AR(1) correlated noise component; lag-1 correlation is about 0.3-0.4 at 5 Hz.
CORRELATED_FRACTION = 0.80
CORRELATION_PHI_AT_200MS = 0.55
SURVEY_BLOCK_PERIOD_S = 0.20


def normalise_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def right_pocket_tag(
    person_x: float,
    person_y: float,
    person_rel_yaw: float,
    *,
    right_offset_m: float = 0.20,
) -> tuple[float, float]:
    """Return the right-pocket tag (x, y) in K9 base_link.

    ``person_rel_yaw`` is the person's heading relative to K9, positive CCW.
    ``right_offset_m`` is a positive distance from the person centre to their
    right-hand pocket; the offset is zero along person-forward and rotates
    with the person.
    """
    if not all(math.isfinite(v) for v in (
        person_x, person_y, person_rel_yaw, right_offset_m
    )):
        raise ValueError("tag geometry inputs must be finite")
    if right_offset_m < 0.0:
        raise ValueError("right_offset_m must be non-negative")
    s = math.sin(person_rel_yaw)
    c = math.cos(person_rel_yaw)
    return (
        person_x + right_offset_m * s,
        person_y - right_offset_m * c,
    )


def _interp_bearing(values: Sequence[float], bearing_deg: float):
    step = 360.0 / len(values)
    position = (bearing_deg % 360.0) / step
    i0 = int(math.floor(position)) % len(values)
    i1 = (i0 + 1) % len(values)
    u = position - math.floor(position)
    a = values[i0]
    b = values[i1]
    return tuple(
        a[k] + (b[k] - a[k]) * u for k in range(len(a))
    )


def survey_bias_for_person(
    person_x: float,
    person_y: float,
) -> tuple[float, ...]:
    """Return the five mean range errors (m) for a person position in base."""
    radius = math.hypot(person_x, person_y)
    bearing = math.degrees(math.atan2(person_y, person_x))
    r_lo = SURVEY_RADII_M[0]
    r_hi = SURVEY_RADII_M[-1]
    lo = _interp_bearing(SURVEY_MEAN_ERROR_M[r_lo], bearing)
    hi = _interp_bearing(SURVEY_MEAN_ERROR_M[r_hi], bearing)
    if radius <= r_lo:
        return tuple(lo)
    if radius >= r_hi:
        return tuple(hi)
    u = (radius - r_lo) / (r_hi - r_lo)
    return tuple(lo[k] + (hi[k] - lo[k]) * u for k in range(5))


class SurveyUwbSimulator:
    """Stateful realistic UWB range generator calibrated to survey_006."""

    def __init__(
        self,
        *,
        seed: int = 7,
        tag_height_m: float = 0.65,
        max_range_m: float = 12.0,
        right_pocket_offset_m: float = 0.20,
        outlier_scale: float = 1.0,
    ) -> None:
        if not math.isfinite(tag_height_m):
            raise ValueError("tag_height_m must be finite")
        if not math.isfinite(max_range_m) or max_range_m <= 0.0:
            raise ValueError("max_range_m must be finite and positive")
        if (
            not math.isfinite(right_pocket_offset_m)
            or right_pocket_offset_m < 0.0
        ):
            raise ValueError("right_pocket_offset_m must be finite and >= 0")
        if not math.isfinite(outlier_scale) or outlier_scale < 0.0:
            raise ValueError("outlier_scale must be finite and >= 0")
        self.rng = random.Random(int(seed))
        self.tag_height_m = float(tag_height_m)
        self.max_range_m = float(max_range_m)
        self.right_pocket_offset_m = float(right_pocket_offset_m)
        self.outlier_scale = float(outlier_scale)
        self._last_t_s: float | None = None
        self._ar_state = [0.0] * len(RESPONDER_IDS)

    def _update_ar(self, k: int, dt_s: float, sigma_m: float) -> float:
        sigma_ar = CORRELATED_FRACTION * sigma_m
        if sigma_m <= 0.0:
            return 0.0
        if dt_s <= 0.0:
            return self.rng.gauss(0.0, sigma_ar)
        phi = math.exp(
            math.log(CORRELATION_PHI_AT_200MS)
            * dt_s / SURVEY_BLOCK_PERIOD_S
        )
        innovation = math.sqrt(max(0.0, 1.0 - phi * phi)) * sigma_ar
        return phi * self._ar_state[k] + self.rng.gauss(0.0, innovation)

    def sample(
        self,
        now_s: float,
        person_x: float,
        person_y: float,
        person_rel_yaw: float,
        anchors_base: Sequence[Sequence[float]],
    ) -> list[float]:
        """Generate one five-responder UwbRanges payload in responder order."""
        if not math.isfinite(now_s):
            raise ValueError("now_s must be finite")
        if len(anchors_base) != len(RESPONDER_IDS):
            raise ValueError("expected five responder anchors")
        if not all(math.isfinite(v) for v in (person_x, person_y,
                                               person_rel_yaw)):
            raise ValueError("person pose must be finite")
        tag_x, tag_y = right_pocket_tag(
            person_x, person_y, person_rel_yaw,
            right_offset_m=self.right_pocket_offset_m,
        )
        tag = (tag_x, tag_y, self.tag_height_m)
        biases = survey_bias_for_person(person_x, person_y)

        if self._last_t_s is None:
            dt_s = 0.0
            self._ar_state = [
                self.rng.gauss(
                    0.0, CORRELATED_FRACTION * NOISE_SIGMA_M[k]
                )
                for k in range(len(RESPONDER_IDS))
            ]
        else:
            dt_s = max(0.0, min(0.5, now_s - self._last_t_s))
            if dt_s > 0.45:
                self._ar_state = [
                    self.rng.gauss(
                        0.0, CORRELATED_FRACTION * NOISE_SIGMA_M[k]
                    )
                    for k in range(len(RESPONDER_IDS))
                ]
            else:
                for k in range(len(RESPONDER_IDS)):
                    self._ar_state[k] = self._update_ar(
                        k, dt_s, NOISE_SIGMA_M[k]
                    )
        self._last_t_s = now_s

        out = []
        for k, anchor in enumerate(anchors_base):
            try:
                ax, ay, az = (float(v) for v in anchor)
            except (TypeError, ValueError):
                out.append(math.nan)
                continue
            if not all(math.isfinite(v) for v in (ax, ay, az)):
                out.append(math.nan)
                continue
            true_range = math.sqrt(
                (ax - tag[0]) ** 2
                + (ay - tag[1]) ** 2
                + (az - tag[2]) ** 2
            )
            if true_range > self.max_range_m:
                out.append(math.nan)
                continue
            if self.rng.random() < MISSING_PROBABILITY[k]:
                out.append(math.nan)
                continue
            sigma = NOISE_SIGMA_M[k]
            sigma_white = sigma * math.sqrt(
                max(0.0, 1.0 - CORRELATED_FRACTION ** 2)
            )
            noise = self._ar_state[k] + self.rng.gauss(0.0, sigma_white)
            measured = true_range + biases[k] + noise
            if (
                self.outlier_scale > 0.0
                and self.rng.random() < OUTLIER_PROBABILITY[k]
            ):
                extra = self.rng.expovariate(1.0 / OUTLIER_MEAN_M[k])
                extra = min(extra, OUTLIER_MAX_M[k]) * self.outlier_scale
                measured += extra
            if measured <= 0.0 or measured > self.max_range_m:
                out.append(math.nan)
            else:
                out.append(round(measured, 2))
        return out
