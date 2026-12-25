"""Callable Mine Disaster Recognition Skills & LLM Tool Schemas.

Implements the teacher's recommended Skill-based Agent tool suite:
  1. assess_roof_delamination   (顶板离层判识 Skill)
  2. assess_water_oil_inrush    (涌水/油水与打滑判识 Skill)
  3. assess_microseismic        (微震前兆异常判识 Skill)
  4. assess_crack_severity      (顶板/侧壁裂缝分级判识 Skill)
  5. predict_coupled_disaster   (多源耦合灾害动态预测 Skill)

Each skill has both a deterministic engineering implementation AND a standard
JSON Schema descriptor (`TOOL_SCHEMAS`) ready for Gemini / OpenAI / Qwen tool calling.
"""

from __future__ import annotations

from typing import Any, Callable, Dict, List

from lunqu_agent.schemas import SkillResult

LEVELS = ["SAFE", "WATCH", "WARNING", "CRITICAL"]


def assess_roof_delamination(
    separation_mm: float,
    rate_mm_per_hr: float,
    anchor_tension_kn: float = 90.0,
) -> SkillResult:
    """Assess coal-mine roof separation & anchor tension instability."""
    score = 0.0
    score += min(0.45, max(0.0, (separation_mm - 10.0) / 110.0))
    score += min(0.40, max(0.0, (rate_mm_per_hr - 0.5) / 18.0))
    score += min(0.15, max(0.0, (anchor_tension_kn - 100.0) / 120.0))
    score = round(min(1.0, score), 3)

    if separation_mm >= 55.0 or rate_mm_per_hr >= 8.0 or score >= 0.75:
        sev, act = 3, "EMERGENCY_RETREAT"
    elif separation_mm >= 30.0 or rate_mm_per_hr >= 3.0 or score >= 0.48:
        sev, act = 2, "REROUTE_AVOID"
    elif separation_mm >= 15.0 or rate_mm_per_hr >= 1.0 or score >= 0.22:
        sev, act = 1, "SLOW_INSPECT"
    else:
        sev, act = 0, "CONTINUE"

    # Simple linear dynamic forecast to 80 mm collapse threshold
    remaining_mm = max(0.0, 80.0 - separation_mm)
    eta_hr = round(remaining_mm / rate_mm_per_hr, 2) if rate_mm_per_hr > 0.2 else None

    return SkillResult(
        skill_name="assess_roof_delamination",
        hazard_type="roof_delamination",
        severity=sev,
        level_label=LEVELS[sev],
        risk_score=score,
        summary=(
            f"顶板离层量 {separation_mm:.1f} mm，离层速率 {rate_mm_per_hr:.2f} mm/h，"
            f"锚杆受力 {anchor_tension_kn:.0f} kN -> 判定 {LEVELS[sev]}"
            + (f"（按当前速率预计 {eta_hr} h 达失稳阈值）" if eta_hr is not None and sev >= 2 else "")
        ),
        metrics={
            "separation_mm": separation_mm,
            "rate_mm_per_hr": rate_mm_per_hr,
            "anchor_tension_kn": anchor_tension_kn,
            "eta_critical_hr": eta_hr,
        },
        recommended_action=act,
    )


def assess_water_oil_inrush(
    fluid_type: str,
    inflow_lpm: float,
    conductivity_us_cm: float,
    surface_mu: float,
    longitudinal_slip: float = 0.0,
    yaw_slip_rad_s: float = 0.0,
) -> SkillResult:
    """Assess water inrush precursor & oil/water low-friction slip hazard."""
    inrush_score = min(0.55, max(0.0, inflow_lpm / 35.0))
    cond_score = min(0.15, max(0.0, (conductivity_us_cm - 500.0) / 3000.0))
    slip_score = min(0.45, max(0.0, (0.45 - surface_mu) * 0.9) + longitudinal_slip * 0.6 + yaw_slip_rad_s * 0.4)
    score = round(min(1.0, max(inrush_score + cond_score, slip_score)), 3)

    if inflow_lpm >= 20.0 or score >= 0.78:
        sev, act = 3, "REROUTE_AVOID"
    elif surface_mu <= 0.15 or inflow_lpm >= 8.0 or longitudinal_slip >= 0.30 or score >= 0.48:
        sev, act = 2, "REROUTE_AVOID"
    elif surface_mu <= 0.30 or inflow_lpm >= 2.0 or longitudinal_slip >= 0.15:
        sev, act = 1, "SLOW_INSPECT"
    else:
        sev, act = 0, "CONTINUE"

    return SkillResult(
        skill_name="assess_water_oil_inrush",
        hazard_type="water_oil_inrush",
        severity=sev,
        level_label=LEVELS[sev],
        risk_score=score,
        summary=(
            f"地面介质 {fluid_type}（摩擦系数 μ={surface_mu:.2f}，涌水量 {inflow_lpm:.1f} L/min，"
            f"实测滑移率 {longitudinal_slip*100:.0f}%）-> 判定 {LEVELS[sev]}"
        ),
        metrics={
            "fluid_type": fluid_type,
            "inflow_lpm": inflow_lpm,
            "conductivity_us_cm": conductivity_us_cm,
            "surface_mu": surface_mu,
            "longitudinal_slip": longitudinal_slip,
        },
        recommended_action=act,
    )


def assess_microseismic(
    energy_j: float,
    peak_freq_hz: float,
    event_rate_per_min: float,
    b_value: float,
    imu_acc_rms: float = 0.05,
) -> SkillResult:
    """Assess microseismic precursor via energy, frequency shift, event rate, and b-value drop."""
    e_score = min(0.40, max(0.0, energy_j / 6000.0))
    rate_score = min(0.25, max(0.0, event_rate_per_min / 20.0))
    b_score = min(0.25, max(0.0, (1.0 - b_value) * 0.55))  # low b-value => large fracture dominance
    freq_score = 0.10 if peak_freq_hz < 35.0 else 0.0
    score = round(min(1.0, e_score + rate_score + b_score + freq_score), 3)

    if energy_j >= 3000.0 or (b_value <= 0.55 and event_rate_per_min >= 10.0) or score >= 0.75:
        sev, act = 3, "EMERGENCY_RETREAT"
    elif energy_j >= 800.0 or b_value <= 0.70 or event_rate_per_min >= 5.0 or score >= 0.45:
        sev, act = 2, "REROUTE_AVOID"
    elif energy_j >= 200.0 or event_rate_per_min >= 2.0:
        sev, act = 1, "SLOW_INSPECT"
    else:
        sev, act = 0, "CONTINUE"

    return SkillResult(
        skill_name="assess_microseismic",
        hazard_type="microseismic",
        severity=sev,
        level_label=LEVELS[sev],
        risk_score=score,
        summary=(
            f"微震能量 {energy_j:.0f} J，主频 {peak_freq_hz:.1f} Hz，频次 {event_rate_per_min:.1f}/min，"
            f"b 值 {b_value:.2f} -> 判定 {LEVELS[sev]}"
        ),
        metrics={
            "energy_j": energy_j,
            "peak_freq_hz": peak_freq_hz,
            "event_rate_per_min": event_rate_per_min,
            "b_value": b_value,
            "imu_acc_rms": imu_acc_rms,
        },
        recommended_action=act,
    )


def assess_crack_severity(
    surface: str,
    width_mm: float,
    length_m: float,
    growth_mm_per_day: float,
    confidence: float = 0.85,
) -> SkillResult:
    """Assess roof/sidewall structural crack severity & propagation rate."""
    roof_weight = 1.25 if surface == "roof" else 1.0
    raw = (width_mm / 12.0 * 0.55 + growth_mm_per_day / 5.0 * 0.35 + length_m / 2.0 * 0.10) * roof_weight
    score = round(min(1.0, max(0.0, raw)), 3)

    if (surface == "roof" and width_mm >= 9.0) or growth_mm_per_day >= 3.5 or score >= 0.78:
        sev, act = 3, "EMERGENCY_RETREAT"
    elif width_mm >= 5.0 or growth_mm_per_day >= 1.2 or score >= 0.48:
        sev, act = 2, "SLOW_INSPECT"
    elif width_mm >= 2.0 or confidence >= 0.60 and width_mm > 0.5:
        sev, act = 1, "SLOW_INSPECT"
    else:
        sev, act = 0, "CONTINUE"

    return SkillResult(
        skill_name="assess_crack_severity",
        hazard_type="crack",
        severity=sev,
        level_label=LEVELS[sev],
        risk_score=score,
        summary=(
            f"{'顶板' if surface == 'roof' else '侧壁'}裂缝宽 {width_mm:.1f} mm、长 {length_m:.2f} m，"
            f"日扩展 {growth_mm_per_day:.2f} mm/d（置信度 {confidence:.2f}）-> 判定 {LEVELS[sev]}"
        ),
        metrics={
            "surface": surface,
            "width_mm": width_mm,
            "length_m": length_m,
            "growth_mm_per_day": growth_mm_per_day,
            "confidence": confidence,
        },
        recommended_action=act,
    )


def predict_coupled_disaster(results_by_type: Dict[str, SkillResult]) -> Dict[str, Any]:
    """Multi-source coupled disaster dynamic risk prediction across invoked skills."""
    delam = results_by_type.get("roof_delamination")
    water = results_by_type.get("water_oil_inrush")
    seismic = results_by_type.get("microseismic")
    crack = results_by_type.get("crack")

    coupled_modes: List[str] = []
    boost = 0.0

    # Coupling Mode 1: Roof Collapse / Caving Precursor (顶板离层 + 微震 + 顶板裂缝)
    delam_s = delam.severity if delam else 0
    seismic_s = seismic.severity if seismic else 0
    crack_s = crack.severity if crack else 0
    water_s = water.severity if water else 0

    if delam_s >= 2 and seismic_s >= 2:
        coupled_modes.append("ROOF_COLLAPSE_COUPLING(顶板离层+微震冒顶高危耦合)")
        boost = max(boost, 0.25 if crack_s < 2 else 0.35)
    elif delam_s >= 2 and crack_s >= 2:
        coupled_modes.append("ROOF_FRACTURE_INSTABILITY(离层+裂缝顶板失稳耦合)")
        boost = max(boost, 0.20)

    # Coupling Mode 2: Water Inrush Breakthrough Precursor (涌水 + 裂缝/离层)
    if water_s >= 2 and (crack_s >= 2 or delam_s >= 2):
        coupled_modes.append("WATER_INRUSH_PRECURSOR(裂隙导水+涌水突水前兆)")
        boost = max(boost, 0.22)

    # Coupling Mode 3: Severe Slip Traction Loss in Hazard Zone (油水打滑 + 灾害区逃生受阻)
    if water and water.metrics.get("surface_mu", 1.0) <= 0.15 and (delam_s >= 1 or seismic_s >= 1):
        coupled_modes.append("TRACTION_ESCAPE_HAZARD(油水极低附着叠加灾害区通行受阻)")
        boost = max(boost, 0.15)

    max_base_score = max([r.risk_score for r in results_by_type.values()], default=0.0)
    combined_score = round(min(1.0, max_base_score + boost), 3)

    max_sev = max([r.severity for r in results_by_type.values()], default=0)
    if coupled_modes and combined_score >= 0.75:
        overall_sev = 3
    elif coupled_modes and combined_score >= 0.50:
        overall_sev = max(2, max_sev)
    else:
        overall_sev = max_sev

    if overall_sev >= 3:
        action, speed_scale = "EMERGENCY_RETREAT", 0.0
    elif overall_sev == 2:
        action, speed_scale = "REROUTE_AVOID", 0.45
    elif overall_sev == 1:
        action, speed_scale = "SLOW_INSPECT", 0.65
    else:
        action, speed_scale = "CONTINUE", 1.0

    return {
        "coupled_modes": coupled_modes,
        "overall_severity": overall_sev,
        "overall_level": LEVELS[overall_sev],
        "overall_risk_score": combined_score,
        "action": action,
        "speed_scale": speed_scale,
    }


SKILL_REGISTRY: Dict[str, Callable[..., Any]] = {
    "assess_roof_delamination": assess_roof_delamination,
    "assess_water_oil_inrush": assess_water_oil_inrush,
    "assess_microseismic": assess_microseismic,
    "assess_crack_severity": assess_crack_severity,
    "predict_coupled_disaster": predict_coupled_disaster,
}


# Standard JSON Schemas for Gemini / OpenAI / Qwen Function Calling
TOOL_SCHEMAS: List[Dict[str, Any]] = [
    {
        "name": "assess_roof_delamination",
        "description": "判识煤矿巷道顶板离层量、离层速率及锚杆受力异常，输出风险分级与失稳时间估计。",
        "parameters": {
            "type": "object",
            "properties": {
                "separation_mm": {"type": "number", "description": "顶板离层位移 (mm)"},
                "rate_mm_per_hr": {"type": "number", "description": "离层速率 (mm/h)"},
                "anchor_tension_kn": {"type": "number", "description": "锚杆拉力 (kN)"},
            },
            "required": ["separation_mm", "rate_mm_per_hr"],
        },
    },
    {
        "name": "assess_water_oil_inrush",
        "description": "判识巷道涌水量、电导率及油水低摩擦导致的履带打滑风险。",
        "parameters": {
            "type": "object",
            "properties": {
                "fluid_type": {"type": "string", "enum": ["none", "water", "oil_water"]},
                "inflow_lpm": {"type": "number", "description": "涌水量 (L/min)"},
                "conductivity_us_cm": {"type": "number", "description": "水体电导率 (uS/cm)"},
                "surface_mu": {"type": "number", "description": "路面估计摩擦系数"},
                "longitudinal_slip": {"type": "number", "description": "轮速纵向滑移率 (0-1)"},
                "yaw_slip_rad_s": {"type": "number", "description": "偏航角速度滑移残差 (rad/s)"},
            },
            "required": ["fluid_type", "inflow_lpm", "conductivity_us_cm", "surface_mu"],
        },
    },
    {
        "name": "assess_microseismic",
        "description": "依据微震能量、主频偏移、事件频次与 b 值下降判识顶板失稳或冲击地压前兆。",
        "parameters": {
            "type": "object",
            "properties": {
                "energy_j": {"type": "number"},
                "peak_freq_hz": {"type": "number"},
                "event_rate_per_min": {"type": "number"},
                "b_value": {"type": "number"},
                "imu_acc_rms": {"type": "number"},
            },
            "required": ["energy_j", "peak_freq_hz", "event_rate_per_min", "b_value"],
        },
    },
    {
        "name": "assess_crack_severity",
        "description": "依据视觉检测的顶板/侧壁裂缝宽度、长度与日扩展速率判识结构破坏风险。",
        "parameters": {
            "type": "object",
            "properties": {
                "surface": {"type": "string", "enum": ["roof", "right_wall", "left_wall"]},
                "width_mm": {"type": "number"},
                "length_m": {"type": "number"},
                "growth_mm_per_day": {"type": "number"},
                "confidence": {"type": "number"},
            },
            "required": ["surface", "width_mm", "length_m", "growth_mm_per_day"],
        },
    },
]
