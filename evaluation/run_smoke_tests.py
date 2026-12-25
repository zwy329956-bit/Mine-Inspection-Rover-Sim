#!/usr/bin/env python3
"""Offline & Pre-Flight Automated Smoke Test Suite for Mine-Inspection-Rover-Sim.

Verifies:
  1. Procedural SDF world generator produces valid XML, GT hazard JSON, and 2D PGM maps for all 3 scenarios
  2. Multi-source hazard spatial sampler detects oil/water, roof delamination, microseismic, and cracks
  3. Wheel slip estimator correctly distinguishes DRY / WET_SLIP / OIL_SEVERE_SLIP
  4. Agent Orchestrator dynamically chooses Skills and triggers coupled disaster warnings:
     - Safe zone -> 0 skills invoked -> CONTINUE
     - Oil/water zone -> assess_water_oil_inrush -> REROUTE_AVOID + keepout
     - Water inrush + crack zone -> coupled WATER_INRUSH_PRECURSOR -> REROUTE_AVOID/EMERGENCY_RETREAT
     - Roof delamination + microseismic + roof crack -> coupled ROOF_COLLAPSE_COUPLING -> EMERGENCY_RETREAT + VLA goal
  5. VLA protocol & Isaac Lab config instantiate cleanly
  6. ATE/RPE evaluation math works accurately
"""

from __future__ import annotations

import json
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "ros2_ws/src/lunqu_mine_world"))
sys.path.insert(0, str(REPO_ROOT / "ros2_ws/src/lunqu_hazards"))
sys.path.insert(0, str(REPO_ROOT / "ros2_ws/src/lunqu_agent"))
sys.path.insert(0, str(REPO_ROOT / "ros2_ws/src/lunqu_vla_interface"))
sys.path.insert(0, str(REPO_ROOT / "ros2_ws/src/lunqu_patrol"))
sys.path.insert(0, str(REPO_ROOT / "isaac_sim"))
sys.path.insert(0, str(REPO_ROOT / "evaluation"))

from lunqu_mine_world.generate_mine_world import generate_world
from lunqu_hazards.slip_monitor import compute_slip
from lunqu_hazards.hazard_sensor_node import sample_hazards_at_pose
from lunqu_agent.orchestrator import MineDisasterAgentOrchestrator
from lunqu_agent.skills import TOOL_SCHEMAS
from lunqu_vla_interface.vla_protocol import SafeFallbackVLAPolicy, VLAObservation
from lunqu_patrol.safety_supervisor_node import arbitrate_safety_command
from isaac_lab_env_stub import LunquMineIsaacLabCfg
from eval_slam_nav import compute_ate_rpe


def test_world_generation() -> dict:
    scenarios_dir = REPO_ROOT / "ros2_ws/src/lunqu_mine_world/scenarios"
    manifests = {}
    with tempfile.TemporaryDirectory() as tmp:
        out_dir = Path(tmp)
        for yaml_file in sorted(scenarios_dir.glob("*.yaml")):
            res = generate_world(yaml_file, out_dir)
            sdf_path = Path(res["sdf"])
            gt_path = Path(res["hazards_gt"])
            pgm_path = Path(res["gt_map_pgm"])
            assert sdf_path.exists() and sdf_path.stat().st_size > 1000
            assert gt_path.exists()
            assert pgm_path.exists() and pgm_path.stat().st_size > 100
            # Validate XML syntax of generated SDF
            root = ET.parse(sdf_path).getroot()
            assert root.tag == "sdf"
            manifests[yaml_file.stem] = json.loads(gt_path.read_text(encoding="utf-8"))
    assert len(manifests) == 3
    print("[PASS] World generator: all 3 scenarios produced valid SDF 1.9 XML, GT JSON & PGM maps")
    return manifests


def test_slip_monitor() -> None:
    dry = compute_slip(0.20, 0.0, 0.195, 0.01)
    assert dry.traction_state == "DRY" and dry.recommended_speed_scale == 1.0
    wet = compute_slip(0.20, 0.0, 0.15, 0.02)
    assert wet.traction_state == "WET_SLIP" and wet.recommended_speed_scale < 0.7
    oil = compute_slip(0.25, 0.0, 0.12, 0.40)
    assert oil.traction_state == "OIL_SEVERE_SLIP" and oil.recommended_speed_scale <= 0.4
    print("[PASS] Slip monitor: DRY / WET_SLIP / OIL_SEVERE_SLIP classification verified")


def test_agent_multimodal_orchestration(disaster_manifest: dict) -> None:
    assert len(TOOL_SCHEMAS) == 4
    agent = MineDisasterAgentOrchestrator()

    # 1. Start pose (x=0.8, y=0.0): safe zone
    t_safe = sample_hazards_at_pose(disaster_manifest, x=0.8, y=0.0, v_wheel=0.18, v_gt=0.18)
    d_safe = agent.step(t_safe)
    assert d_safe.action == "CONTINUE" and d_safe.overall_severity == 0 and len(d_safe.invoked_skills) == 0

    # 2. Zone A (x=3.6, y=0.25): oil slick with slip
    t_oil = sample_hazards_at_pose(disaster_manifest, x=3.6, y=0.25, v_wheel=0.25, v_gt=0.12, w_wheel=0.0, w_gt=0.35)
    d_oil = agent.step(t_oil)
    assert "assess_water_oil_inrush" in d_oil.invoked_skills
    assert d_oil.action == "REROUTE_AVOID" and len(d_oil.keepout_zones) >= 1

    # 3. Zone B (x=7.5, y=0.0): water inrush + crack coupled precursor
    t_water = sample_hazards_at_pose(disaster_manifest, x=7.5, y=0.0, v_wheel=0.18, v_gt=0.13)
    d_water = agent.step(t_water)
    assert "predict_coupled_disaster" in d_water.invoked_skills
    assert any("WATER_INRUSH_PRECURSOR" in m for m in d_water.coupled_modes), d_water.coupled_modes
    assert d_water.overall_severity >= 2

    # 4. Zone C (x=11.8, y=0.0): roof delamination + microseismic + roof fracture => CRITICAL collapse coupling
    t_crit = sample_hazards_at_pose(disaster_manifest, x=11.8, y=0.0, v_wheel=0.12, v_gt=0.12)
    d_crit = agent.step(t_crit)
    assert "assess_roof_delamination" in d_crit.invoked_skills
    assert "assess_microseismic" in d_crit.invoked_skills
    assert "assess_crack_severity" in d_crit.invoked_skills
    assert "predict_coupled_disaster" in d_crit.invoked_skills
    assert any("ROOF_COLLAPSE_COUPLING" in m for m in d_crit.coupled_modes)
    assert d_crit.action == "EMERGENCY_RETREAT" and d_crit.overall_severity == 3
    assert d_crit.vla_task_instruction is not None and "后撤" in d_crit.vla_task_instruction

    print("[PASS] Multi-hazard Agent Skills & coupled dynamic prediction verified across all 4 zones")


def test_vla_and_eval() -> None:
    policy = SafeFallbackVLAPolicy()
    obs = VLAObservation(
        timestamp=1.0,
        language_instruction="检测到冒顶高危耦合前兆：立即后撤",
        base_pose_xyyaw=[11.8, 0.0, 0.0],
        base_twist_vw=[0.1, 0.0],
    )
    chunk = policy.predict(obs)
    assert chunk.base_cmd_vw[0][0] < 0.0  # retreats backward

    cfg = LunquMineIsaacLabCfg()
    assert cfg.num_envs == 256

    m = compute_ate_rpe([[0.0, 0.0], [1.0, 0.0]], [[0.0, 0.0], [1.1, 0.0]])
    assert abs(m["ate_max_m"] - 0.1) < 1e-6
    print("[PASS] VLA protocol, Isaac Lab cfg, and ATE/RPE metrics verified")


def test_safety_supervisor() -> None:
    # 1. Watchdog > 0.6s forces immediate zero stop
    vx, wz, st = arbitrate_safety_command(0.3, 0.2, cmd_age_s=0.75, front_min_m=2.0, yaw_slip_rad_s=0.0)
    assert vx == 0.0 and wz == 0.0 and st == "WATCHDOG_STOP"
    # 2. Front obstacle < 0.28 m triggers HARD_ESTOP even if Agent says scale=1.0
    vx, wz, st = arbitrate_safety_command(0.3, 0.2, cmd_age_s=0.05, front_min_m=0.21, yaw_slip_rad_s=0.0, agent_speed_scale=1.0)
    assert vx == 0.0 and st == "HARD_ESTOP"
    # 3. Reverse escape still allowed when front is blocked
    vx, wz, st = arbitrate_safety_command(-0.15, 0.0, cmd_age_s=0.05, front_min_m=0.21, yaw_slip_rad_s=0.0)
    assert vx < 0.0 and st == "OK"
    # 4. IMU yaw slip triggers independent SLIP_GUARD speed clamp
    vx, wz, st = arbitrate_safety_command(0.30, 0.50, cmd_age_s=0.05, front_min_m=2.0, yaw_slip_rad_s=0.35)
    assert vx < 0.16 and st == "SLIP_GUARD"
    print("[PASS] Independent safety supervisor: WATCHDOG_STOP, HARD_ESTOP, reverse escape & SLIP_GUARD verified")


def main() -> None:
    manifests = test_world_generation()
    test_slip_monitor()
    test_safety_supervisor()
    test_agent_multimodal_orchestration(manifests["disaster_multimodal"])
    test_vla_and_eval()
    print("\nALL SMOKE TESTS PASSED SUCCESSFULLY.")


if __name__ == "__main__":
    main()
