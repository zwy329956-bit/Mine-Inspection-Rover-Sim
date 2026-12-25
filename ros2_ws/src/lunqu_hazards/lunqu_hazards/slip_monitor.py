"""Real-time wheel slip & oil/water traction anomaly detector.

Compares wheel-encoder odometry velocity (v_wheel, w_wheel) against
ground-truth / IMU-fused velocity (v_ref, w_ref) to estimate longitudinal
slip ratio and asymmetric yaw slip over oil/water mine patches.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class SlipEstimate:
    longitudinal_slip: float
    yaw_slip_rad_s: float
    traction_state: str  # DRY | WET_SLIP | OIL_SEVERE_SLIP
    recommended_speed_scale: float


def compute_slip(
    v_wheel: float,
    w_wheel: float,
    v_ref: float,
    w_ref: float,
) -> SlipEstimate:
    denom = max(abs(v_wheel), abs(v_ref), 0.08)
    if abs(v_wheel) < 0.03 and abs(v_ref) < 0.03:
        long_slip = 0.0
    else:
        long_slip = min(1.0, abs(v_wheel - v_ref) / denom)

    yaw_slip = abs(w_wheel - w_ref)

    if long_slip >= 0.35 or yaw_slip >= 0.32:
        return SlipEstimate(
            longitudinal_slip=round(long_slip, 4),
            yaw_slip_rad_s=round(yaw_slip, 4),
            traction_state="OIL_SEVERE_SLIP",
            recommended_speed_scale=0.35,
        )
    if long_slip >= 0.16 or yaw_slip >= 0.15:
        return SlipEstimate(
            longitudinal_slip=round(long_slip, 4),
            yaw_slip_rad_s=round(yaw_slip, 4),
            traction_state="WET_SLIP",
            recommended_speed_scale=0.60,
        )
    return SlipEstimate(
        longitudinal_slip=round(long_slip, 4),
        yaw_slip_rad_s=round(yaw_slip, 4),
        traction_state="DRY",
        recommended_speed_scale=1.0,
    )
