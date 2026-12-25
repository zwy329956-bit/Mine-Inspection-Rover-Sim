"""Mine Disaster Agent Orchestrator.

Dynamically selects and composes the appropriate disaster-recognition Skills
based on the active multi-source sensing context, performs coupled dynamic
prediction, generates Nav2 keepout zones, and emits VLA task goals when
embodied intervention/inspection is warranted.
"""

from __future__ import annotations

import time
from typing import Any, Dict, List, Optional

from lunqu_agent.schemas import AgentDecision, SkillResult
from lunqu_agent.skills import (
    assess_crack_severity,
    assess_microseismic,
    assess_roof_delamination,
    assess_water_oil_inrush,
    predict_coupled_disaster,
)


class MineDisasterAgentOrchestrator:
    """Adaptive Skill-calling brain with deterministic offline execution and pluggable LLM hook."""

    def __init__(self, llm_planner: Optional[Any] = None) -> None:
        self.llm_planner = llm_planner

    def select_skills(self, telemetry: Dict[str, Any]) -> List[str]:
        """Choose which Skills to invoke based on observed sensing anomalies."""
        selected: List[str] = []
        delam = telemetry.get("roof_delamination", {})
        water = telemetry.get("water_oil_inrush", {})
        seismic = telemetry.get("microseismic", {})
        crack = telemetry.get("crack", {})

        if delam.get("detected") or float(delam.get("separation_mm", 0.0)) >= 12.0:
            selected.append("assess_roof_delamination")
        if (
            water.get("detected")
            or float(water.get("inflow_lpm", 0.0)) >= 1.5
            or float(water.get("surface_mu", 1.0)) <= 0.35
            or float(water.get("longitudinal_slip", 0.0)) >= 0.15
        ):
            selected.append("assess_water_oil_inrush")
        if seismic.get("detected") or float(seismic.get("energy_j", 0.0)) >= 150.0:
            selected.append("assess_microseismic")
        if crack.get("detected") or float(crack.get("width_mm", 0.0)) >= 1.0:
            selected.append("assess_crack_severity")

        return selected

    def step(self, telemetry: Dict[str, Any]) -> AgentDecision:
        pose = telemetry.get("pose", {"x": 0.0, "y": 0.0})
        ts = float(telemetry.get("timestamp", time.time()))
        selected = self.select_skills(telemetry)

        results_by_type: Dict[str, SkillResult] = {}
        invoked_trace: List[str] = []

        for skill_name in selected:
            if skill_name == "assess_roof_delamination":
                d = telemetry["roof_delamination"]
                res = assess_roof_delamination(
                    float(d.get("separation_mm", 0.0)),
                    float(d.get("rate_mm_per_hr", 0.0)),
                    float(d.get("anchor_tension_kn", 90.0)),
                )
            elif skill_name == "assess_water_oil_inrush":
                w = telemetry["water_oil_inrush"]
                res = assess_water_oil_inrush(
                    str(w.get("fluid_type", "water")),
                    float(w.get("inflow_lpm", 0.0)),
                    float(w.get("conductivity_us_cm", 120.0)),
                    float(w.get("surface_mu", 0.88)),
                    float(w.get("longitudinal_slip", 0.0)),
                    float(w.get("yaw_slip_rad_s", 0.0)),
                )
            elif skill_name == "assess_microseismic":
                s = telemetry["microseismic"]
                res = assess_microseismic(
                    float(s.get("energy_j", 0.0)),
                    float(s.get("peak_freq_hz", 85.0)),
                    float(s.get("event_rate_per_min", 0.0)),
                    float(s.get("b_value", 1.1)),
                    float(s.get("imu_acc_rms", 0.05)),
                )
            elif skill_name == "assess_crack_severity":
                c = telemetry["crack"]
                res = assess_crack_severity(
                    str(c.get("surface", "roof")),
                    float(c.get("width_mm", 0.0)),
                    float(c.get("length_m", 0.0)),
                    float(c.get("growth_mm_per_day", 0.0)),
                    float(c.get("confidence", 0.8)),
                )
            else:
                continue

            results_by_type[res.hazard_type] = res
            invoked_trace.append(skill_name)

        if len(results_by_type) >= 2:
            invoked_trace.append("predict_coupled_disaster")

        coupled = predict_coupled_disaster(results_by_type)

        # Generate Nav2 semantic keepout zones when REROUTE_AVOID or EMERGENCY_RETREAT
        keepouts: List[Dict[str, float]] = []
        if coupled["action"] in ("REROUTE_AVOID", "EMERGENCY_RETREAT"):
            keepouts.append({
                "x": round(float(pose.get("x", 0.0)) + 0.6, 3),
                "y": round(float(pose.get("y", 0.0)), 3),
                "radius": 0.9 if coupled["action"] == "EMERGENCY_RETREAT" else 0.65,
            })

        # Emit VLA natural-language task goal for Phase-2 embodied arm/navigation control
        vla_goal: Optional[str] = None
        if coupled["action"] == "EMERGENCY_RETREAT":
            vla_goal = "检测到冒顶/突水高危耦合前兆：立即沿安全路径后撤 2.5 m，并在安全支护区部署声光警戒标。"
        elif coupled["action"] == "REROUTE_AVOID":
            if "water_oil_inrush" in results_by_type:
                vla_goal = "前方存在油水低附着/涌水区：绕行至干爽巷帮侧低速通过，并用机械臂探头复测积水边界。"
            else:
                vla_goal = "前方存在中高级灾害区：自动重规划避让路径并保持安全距。"
        elif coupled["action"] == "SLOW_INSPECT" and "crack" in results_by_type:
            vla_goal = "减速至 0.10 m/s，对准顶板/侧壁裂缝执行近距高清取证与机械臂超声波测深。"

        if not results_by_type:
            rationale = "各灾害传感器指标正常，无需调用专项判识 Skill，保持常规巡检。"
        else:
            parts = [r.summary for r in results_by_type.values()]
            if coupled["coupled_modes"]:
                parts.append("耦合预警：" + "；".join(coupled["coupled_modes"]))
            rationale = " | ".join(parts)

        return AgentDecision(
            timestamp=ts,
            pose={"x": float(pose.get("x", 0.0)), "y": float(pose.get("y", 0.0))},
            invoked_skills=invoked_trace,
            skill_results=[r.to_dict() for r in results_by_type.values()],
            coupled_modes=coupled["coupled_modes"],
            overall_severity=coupled["overall_severity"],
            overall_level=coupled["overall_level"],
            overall_risk_score=coupled["overall_risk_score"],
            action=coupled["action"],
            speed_scale=coupled["speed_scale"],
            keepout_zones=keepouts,
            vla_task_instruction=vla_goal,
            rationale=rationale,
        )
