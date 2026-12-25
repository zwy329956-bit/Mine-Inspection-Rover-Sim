"""Data schemas for multi-source mine disaster Skills, Agent decisions, and tool traces."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from typing import Any, Dict, List, Optional


@dataclass
class SkillResult:
    skill_name: str
    hazard_type: str
    severity: int             # 0=SAFE, 1=WATCH, 2=WARNING, 3=CRITICAL
    level_label: str          # SAFE | WATCH | WARNING | CRITICAL
    risk_score: float         # 0.0 .. 1.0
    summary: str
    metrics: Dict[str, Any] = field(default_factory=dict)
    recommended_action: str = "CONTINUE"  # CONTINUE | SLOW_INSPECT | REROUTE_AVOID | EMERGENCY_RETREAT

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass
class AgentDecision:
    timestamp: float
    pose: Dict[str, float]
    invoked_skills: List[str]
    skill_results: List[Dict[str, Any]]
    coupled_modes: List[str]
    overall_severity: int
    overall_level: str
    overall_risk_score: float
    action: str               # CONTINUE | SLOW_INSPECT | REROUTE_AVOID | EMERGENCY_RETREAT
    speed_scale: float
    keepout_zones: List[Dict[str, float]]
    vla_task_instruction: Optional[str]
    rationale: str

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)
