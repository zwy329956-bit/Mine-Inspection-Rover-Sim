"""Unified Agent + VLA Embodied Control Protocol (LeRobot / OpenVLA / Isaac-GR00T ready).

Bridges High-Level Disaster Agent (natural language task goals from lunqu_agent)
with Low-Level Vision-Language-Action (VLA) visuomotor policies controlling:
  - Tracked mobile base: (vx, wz)
  - Optional 4-DoF inspection manipulator: [yaw, shoulder, elbow, wrist] + gripper
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import asdict, dataclass, field
from typing import Any, Dict, List, Optional


@dataclass
class VLAObservation:
    timestamp: float
    language_instruction: str
    base_pose_xyyaw: List[float]                # [x, y, yaw]
    base_twist_vw: List[float]                  # [vx, wz]
    arm_joint_positions: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0])
    hazard_summary: Dict[str, Any] = field(default_factory=dict)
    camera_refs: Dict[str, str] = field(default_factory=dict)  # top_cam / side_cam / front_rgbd frame paths

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass
class VLAActionChunk:
    """Action chunk predicted by VLA policy (horizon H steps)."""
    base_cmd_vw: List[List[float]]              # [[vx, wz], ...]
    arm_joint_targets: List[List[float]]        # [[j1, j2, j3, j4], ...]
    gripper_cmd: List[float]                    # [0.0=open .. 1.0=close]
    policy_name: str = "safe_fallback"
    confidence: float = 1.0

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


class VLAPolicyAdapter(ABC):
    """Abstract adapter for plugging in OpenVLA, pi0, LeRobot ACT/Diffusion, or Isaac-GR00T."""

    @abstractmethod
    def predict(self, obs: VLAObservation) -> VLAActionChunk:
        raise NotImplementedError


class SafeFallbackVLAPolicy(VLAPolicyAdapter):
    """Deterministic safety fallback used before a trained VLA checkpoint is attached."""

    def predict(self, obs: VLAObservation) -> VLAActionChunk:
        instr = obs.language_instruction
        if "后撤" in instr or "EMERGENCY" in instr:
            return VLAActionChunk(
                base_cmd_vw=[[-0.15, 0.0]],
                arm_joint_targets=[[0.0, -0.4, 0.8, 0.0]],
                gripper_cmd=[0.0],
                policy_name="safe_fallback_retreat",
            )
        if "减速" in instr or "取证" in instr:
            return VLAActionChunk(
                base_cmd_vw=[[0.08, 0.0]],
                arm_joint_targets=[[0.0, 0.3, -0.4, 0.2]],
                gripper_cmd=[0.0],
                policy_name="safe_fallback_inspect",
            )
        return VLAActionChunk(
            base_cmd_vw=[[0.0, 0.0]],
            arm_joint_targets=[obs.arm_joint_positions],
            gripper_cmd=[0.0],
            policy_name="safe_fallback_hold",
        )
