#!/usr/bin/env python3
"""Isaac Lab Manager-Based RL / VLA Training Environment Skeleton for Lunqu Rover.

Designed for Phase-2 high-parallelism training on an RTX GPU workstation:
  - Domain randomization over ground friction (dry rock mu=0.85 vs oil/water mu=0.08-0.25)
  - Randomized scattered rubble height fields & low-light exposure
  - Shared action space with lunqu_vla_interface (base vx/wz + optional 4-DoF arm)
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Tuple


@dataclass
class LunquMineIsaacLabCfg:
    """Drop-in configuration blueprint for Isaac Lab DirectRLEnv / ManagerBasedRLEnv."""
    num_envs: int = 256
    episode_length_s: float = 45.0
    decimation: int = 4
    sim_dt: float = 0.005

    # Domain Randomization ranges matching complex_oil_rock.yaml & disaster_multimodal.yaml
    floor_friction_range: Tuple[float, float] = (0.10, 0.90)
    asymmetric_track_friction_prob: float = 0.35
    boulder_density_per_10m: Tuple[int, int] = (2, 6)
    headlight_intensity_range: Tuple[float, float] = (400.0, 1400.0)
    dust_fog_density_range: Tuple[float, float] = (0.0, 0.18)

    # Reward weights for slip-resistant navigation + obstacle/hazard avoidance
    reward_weights: dict = field(default_factory=lambda: {
        "track_lin_vel": 1.5,
        "track_ang_vel": 0.8,
        "penalize_wheel_slip": -1.2,
        "penalize_oil_puddle_entry": -2.0,
        "penalize_boulder_collision": -10.0,
        "penalize_roll_pitch_instability": -0.6,
        "reach_inspection_waypoint": 5.0,
    })

    # Optional Phase-2 manipulator + VLA observation keys
    enable_arm: bool = False
    camera_keys: Tuple[str, ...] = ("top_cam", "side_cam", "front_rgbd")


if __name__ == "__main__":
    cfg = LunquMineIsaacLabCfg()
    print("Lunqu Isaac Lab Env Config Ready:", cfg)
