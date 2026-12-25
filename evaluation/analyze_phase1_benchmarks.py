#!/usr/bin/env python3
"""Analyze Phase 1 Gazebo Harmonic Benchmark Logs & Render Quantitative Comparison Plots."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Dict, List

import matplotlib
matplotlib.use("Agg")
import matplotlib.patches as mpatches
import matplotlib.pyplot as plt
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
RESULTS_DIR = REPO_ROOT / "evaluation/results"
WORLDS_DIR = REPO_ROOT / "ros2_ws/src/lunqu_mine_world/worlds"
OUT_PNG = REPO_ROOT / "docs/img/phase1-sim-benchmark.png"
OUT_JSON = RESULTS_DIR / "phase1_summary.json"


def _load_jsonl(p: Path) -> List[Dict[str, Any]]:
    if not p.exists():
        return []
    return [json.loads(line) for line in p.read_text(encoding="utf-8").splitlines() if line.strip()]


def _ate_rpe(gt: List[List[float]], est: List[List[float]]) -> Dict[str, float]:
    pairs = [(g, e) for g, e in zip(gt, est) if g is not None and e is not None]
    if not pairs:
        return {"samples": 0, "ate_rmse_m": 0.0, "ate_max_m": 0.0, "rpe_rmse_m": 0.0}
    errs = [math.hypot(g[0] - e[0], g[1] - e[1]) for g, e in pairs]
    rpes = []
    for i in range(1, len(pairs)):
        dg = math.hypot(pairs[i][0][0] - pairs[i - 1][0][0], pairs[i][0][1] - pairs[i - 1][0][1])
        de = math.hypot(pairs[i][1][0] - pairs[i - 1][1][0], pairs[i][1][1] - pairs[i - 1][1][1])
        rpes.append((dg - de) ** 2)
    return {
        "samples": len(pairs),
        "ate_rmse_m": round(math.sqrt(sum(e * e for e in errs) / len(errs)), 4),
        "ate_max_m": round(max(errs), 4),
        "rpe_rmse_m": round(math.sqrt(sum(rpes) / len(rpes)), 4) if rpes else 0.0,
    }


def _yaw_err_deg(gt_yaws: List[float], est_yaws: List[float]) -> float:
    errs = []
    for g, e in zip(gt_yaws, est_yaws):
        d = (g - e + math.pi) % (2 * math.pi) - math.pi
        errs.append(d * d)
    return round(math.degrees(math.sqrt(sum(errs) / len(errs))), 2) if errs else 0.0


def summarize_patrol(rows: List[Dict[str, Any]]) -> Dict[str, Any]:
    if not rows:
        return {"samples": 0}
    gt_xy = [r["gt_xy"] for r in rows]
    wh_xy = [r["wheel_xy"] for r in rows]
    ek_xy = [r["ekf_xy"] for r in rows]
    sl_xy = [r.get("slam_xy") for r in rows]

    dist_m = sum(
        math.hypot(gt_xy[i][0] - gt_xy[i - 1][0], gt_xy[i][1] - gt_xy[i - 1][1])
        for i in range(1, len(gt_xy))
    )
    dry_slips = [r["longitudinal_slip"] for r in rows if not r.get("in_oil_water") and abs(r["v_wheel"]) > 0.05]
    oil_slips = [r["longitudinal_slip"] for r in rows if r.get("in_oil_water") and abs(r["v_wheel"]) > 0.05]
    dry_yaw_slips = [r["yaw_slip_imu"] for r in rows if not r.get("in_oil_water") and abs(r["v_wheel"]) > 0.05]
    oil_yaw_slips = [r["yaw_slip_imu"] for r in rows if r.get("in_oil_water") and abs(r["v_wheel"]) > 0.05]

    front_mins = [r["front_min_m"] for r in rows if r["front_min_m"] < 9.0]
    skills_seen = sorted({sk for r in rows for sk in r.get("agent_skills", [])})
    actions_seen = sorted({r.get("agent_action", "CONTINUE") for r in rows})
    oil_samples = sum(1 for r in rows if r.get("in_oil_water"))

    return {
        "samples": len(rows),
        "duration_s": rows[-1]["t_elapsed"],
        "distance_traveled_m": round(dist_m, 3),
        "final_gt_xy": gt_xy[-1],
        "waypoints_reached": rows[-1]["wp_idx"],
        "wheel_odom_ate_rpe": _ate_rpe(gt_xy, wh_xy),
        "ekf_fusion_ate_rpe": _ate_rpe(gt_xy, ek_xy),
        "slam_tf_ate_rpe": _ate_rpe(gt_xy, sl_xy),
        "wheel_yaw_rmse_deg": _yaw_err_deg([r["gt_yaw"] for r in rows], [r["wheel_yaw"] for r in rows]),
        "ekf_yaw_rmse_deg": _yaw_err_deg([r["gt_yaw"] for r in rows], [r["ekf_yaw"] for r in rows]),
        "min_front_clearance_m": round(min(front_mins), 3) if front_mins else None,
        "oil_water_samples": oil_samples,
        "dry_mean_slip": round(sum(dry_slips) / len(dry_slips), 4) if dry_slips else 0.0,
        "oil_mean_slip": round(sum(oil_slips) / len(oil_slips), 4) if oil_slips else 0.0,
        "oil_max_slip": round(max(oil_slips), 4) if oil_slips else 0.0,
        "dry_mean_yaw_slip": round(sum(dry_yaw_slips) / len(dry_yaw_slips), 4) if dry_yaw_slips else 0.0,
        "oil_mean_yaw_slip": round(sum(oil_yaw_slips) / len(oil_yaw_slips), 4) if oil_yaw_slips else 0.0,
        "agent_skills_triggered": skills_seen,
        "agent_actions_seen": actions_seen,
        "hard_estops": sum(1 for r in rows if r.get("safety_state") == "HARD_ESTOP"),
    }


def summarize_estop(rows: List[Dict[str, Any]]) -> Dict[str, Any]:
    if not rows:
        return {"samples": 0, "triggered": False}
    estops = [r for r in rows if r.get("safety", {}).get("state") == "HARD_ESTOP"]
    first_estop = estops[0] if estops else None
    min_front = min((r.get("safety", {}).get("front_min_m", 9.9) for r in rows), default=9.9)
    final_vx = rows[-1].get("v_gt", 0.0)
    final_x = rows[-1].get("gt_x", 0.0)
    # boulder_1 front face is at 4.9 - 0.38/2 = 4.71 m; rover front bumper is gt_x + 0.16 m
    clearance_to_boulder = round(4.71 - (final_x + 0.16), 3)
    return {
        "samples": len(rows),
        "triggered": len(estops) > 0,
        "trigger_time_s": first_estop["t"] if first_estop else None,
        "trigger_front_m": first_estop["safety"].get("front_min_m") if first_estop else None,
        "min_front_sensor_m": round(min_front, 3),
        "final_gt_x": final_x,
        "final_v_gt_mps": final_vx,
        "stopped_before_boulder": clearance_to_boulder > 0.0,
        "est_bumper_clearance_m": clearance_to_boulder,
    }


def render_plots(
    fusion_rows: List[Dict[str, Any]],
    stress_rows: List[Dict[str, Any]],
    estop_rows: List[Dict[str, Any]],
) -> None:
    gt_manifest = json.loads((WORLDS_DIR / "complex_oil_rock_hazards_gt.json").read_text(encoding="utf-8"))
    hz = gt_manifest["hazards"]

    OUT_PNG.parent.mkdir(parents=True, exist_ok=True)
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 8.2), dpi=180)
    fig.patch.set_facecolor("#faf8f5")

    # Panel A: Trajectories in complex_oil_rock roadway (GT vs Wheel vs EKF vs SLAM)
    ax = axes[0, 0]
    for wz in hz.get("oil_water_zones", []):
        c = "#7c3aed" if "oil" in wz["fluid_type"] else "#1d4ed8"
        ax.add_patch(mpatches.Rectangle(
            (wz["x"] - wz["length"] / 2, wz["y"] - wz["width"] / 2),
            wz["length"], wz["width"], facecolor=c, alpha=0.25, edgecolor=c, lw=1.2
        ))
    for rk in hz.get("boulders", []):
        ax.add_patch(mpatches.Rectangle(
            (rk["x"] - rk["sx"] / 2, rk["y"] - rk["sy"] / 2),
            rk["sx"], rk["sy"], facecolor="#78350f", edgecolor="#f59e0b", lw=1.2
        ))
    if stress_rows:
        sgx = [r["gt_xy"][0] for r in stress_rows]
        sgy = [r["gt_xy"][1] for r in stress_rows]
        ax.plot(sgx, sgy, color="#94a3b8", lw=2.0, linestyle="-", alpha=0.85, label="Stress Run GT (no oil avoid, 8.0m)")
    if fusion_rows:
        gx = [r["gt_xy"][0] for r in fusion_rows]
        gy = [r["gt_xy"][1] for r in fusion_rows]
        wx = [r["wheel_xy"][0] for r in fusion_rows]
        wy = [r["wheel_xy"][1] for r in fusion_rows]
        ex = [r["ekf_xy"][0] for r in fusion_rows]
        ey = [r["ekf_xy"][1] for r in fusion_rows]
        sx = [r["slam_xy"][0] for r in fusion_rows if r.get("slam_xy")]
        sy = [r["slam_xy"][1] for r in fusion_rows if r.get("slam_xy")]
        ax.plot(gx, gy, color="#059669", lw=2.3, label="Avoid-Oil Run GT (4.7m)")
        if sx:
            ax.plot(sx, sy, ":", color="#111827", lw=2.0, label="Cartographer SLAM (LiDAR+IMU)")
        ax.plot(ex, ey, "-.", color="#2563eb", lw=1.4, alpha=0.85, label="EKF (Wheel+IMU)")
        ax.plot(wx, wy, "--", color="#dc2626", lw=1.3, alpha=0.80, label="Wheel Odom (raw)")
        max_y = max(gy)
        ax.set_ylim(-1.35, max(1.45, max_y + 1.0))
    else:
        ax.set_ylim(-1.35, 1.35)
    # Draw coal roadway walls (main corridor + L-bend branch)
    ax.plot([0, 11, 11], [1.0, 1.0, 9.0], color="#1f2937", lw=1.6)
    ax.plot([0, 13, 13], [-1.0, -1.0, 9.0], color="#1f2937", lw=1.6)
    ax.set_title("A. Autonomous Patrol Trajectories (complex_oil_rock)", fontsize=10.5, fontweight="bold")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_xlim(-0.2, 13.6)
    ax.legend(fontsize=7.2, loc="upper left")
    ax.grid(True, linestyle=":", alpha=0.4)

    # Panel B: Localization Error over Time on the 8.04m Stress Run (Wheel vs EKF vs Cartographer SLAM)
    ax = axes[0, 1]
    ref_rows = stress_rows if stress_rows else fusion_rows
    if ref_rows:
        ts = [r["t_elapsed"] for r in ref_rows]
        w_err = [math.hypot(r["gt_xy"][0] - r["wheel_xy"][0], r["gt_xy"][1] - r["wheel_xy"][1]) for r in ref_rows]
        e_err = [math.hypot(r["gt_xy"][0] - r["ekf_xy"][0], r["gt_xy"][1] - r["ekf_xy"][1]) for r in ref_rows]
        ax.plot(ts, w_err, color="#dc2626", lw=1.8, label="Wheel Odom ATE (m)")
        ax.plot(ts, e_err, color="#2563eb", lw=1.8, label="EKF (Wheel+IMU) ATE (m)")
        s_ts = [r["t_elapsed"] for r in ref_rows if r.get("slam_xy")]
        s_err = [math.hypot(r["gt_xy"][0] - r["slam_xy"][0], r["gt_xy"][1] - r["slam_xy"][1]) for r in ref_rows if r.get("slam_xy")]
        if s_ts:
            ax.plot(s_ts, s_err, color="#059669", lw=1.8, label="Cartographer SLAM ATE (m)")
    ax.set_title("B. Position Drift Comparison (8.04 m Oil/Water Stress Run)", fontsize=10.5, fontweight="bold")
    ax.set_xlabel("Elapsed Time (s)")
    ax.set_ylabel("Position Error (m)")
    ax.legend(fontsize=8)
    ax.grid(True, linestyle=":", alpha=0.4)

    # Panel C: Real-Time Slip & Heading Residual (Dry vs Oil/Water)
    ax = axes[1, 0]
    if stress_rows:
        ts = [r["t_elapsed"] for r in stress_rows]
        lslip = [r["longitudinal_slip"] * 100.0 for r in stress_rows]
        yslip = [r["yaw_slip_imu"] for r in stress_rows]
        ax.plot(ts, lslip, color="#7c3aed", lw=1.6, label="Longitudinal Slip (%)")
        ax2 = ax.twinx()
        ax2.plot(ts, yslip, color="#d97706", lw=1.3, alpha=0.85, label="IMU Yaw Slip (rad/s)")
        ax2.set_ylabel("Yaw Slip |w_wheel - w_imu| (rad/s)", color="#b45309", fontsize=8.5)
        for r in stress_rows:
            if r.get("in_oil_water"):
                ax.axvspan(r["t_elapsed"] - 0.05, r["t_elapsed"] + 0.05, color="#3b82f6", alpha=0.14)
        ax.legend(loc="upper left", fontsize=8)
        ax2.legend(loc="upper right", fontsize=8)
    ax.set_title("C. Wheel Slip Ratio & Oil/Water Patch Crossing (shaded)", fontsize=10.5, fontweight="bold")
    ax.set_xlabel("Elapsed Time (s)")
    ax.set_ylabel("Longitudinal Slip (%)", color="#6d28d9")
    ax.grid(True, linestyle=":", alpha=0.4)

    # Panel D: Independent Safety Supervisor HARD_ESTOP Verification (Agent Disabled)
    ax = axes[1, 1]
    if estop_rows:
        ts = [r["t"] for r in estop_rows]
        dists = [min(2.0, r.get("safety", {}).get("front_min_m", 2.0)) for r in estop_rows]
        v_gt = [r.get("v_gt", 0.0) for r in estop_rows]
        ax.plot(ts, dists, color="#2563eb", lw=1.8, label="Front LiDAR/Sonar Dist (m)")
        ax.axhline(0.30, color="#dc2626", linestyle="--", lw=1.3, label="Hard E-Stop Threshold (0.30 m)")
        ax2 = ax.twinx()
        ax2.plot(ts, v_gt, color="#059669", lw=1.8, label="Actual Rover Speed v_gt (m/s)")
        ax2.set_ylabel("Velocity (m/s)", color="#047857", fontsize=8.5)
        ax2.set_ylim(-0.05, 0.42)
        ax.legend(loc="upper right", fontsize=8)
        ax2.legend(loc="lower right", fontsize=8)
    ax.set_title("D. Independent Low-Level HARD_ESTOP (Agent Disabled)", fontsize=10.5, fontweight="bold")
    ax.set_xlabel("Elapsed Time (s)")
    ax.set_ylabel("Front Obstacle Distance (m)", color="#1d4ed8")
    ax.grid(True, linestyle=":", alpha=0.4)

    fig.suptitle("Lunqu Phase-1 Gazebo Harmonic Real-Simulation Verification & Ablation Metrics",
                 fontsize=13, fontweight="bold", y=0.98)
    plt.tight_layout(rect=[0, 0.02, 1, 0.94])
    fig.savefig(OUT_PNG)
    print(f"Saved Phase-1 benchmark figure -> {OUT_PNG}")


def main() -> None:
    fusion_rows = _load_jsonl(RESULTS_DIR / "run_fusion_avoid.jsonl")
    stress_rows = _load_jsonl(RESULTS_DIR / "run_pure_oil_stress.jsonl")
    estop_rows = _load_jsonl(RESULTS_DIR / "run_estop_verify.jsonl")

    summary = {
        "run_fusion_avoid": summarize_patrol(fusion_rows),
        "run_pure_oil_stress": summarize_patrol(stress_rows),
        "run_estop_verify": summarize_estop(estop_rows),
    }
    OUT_JSON.write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    render_plots(fusion_rows, stress_rows, estop_rows)


if __name__ == "__main__":
    main()
