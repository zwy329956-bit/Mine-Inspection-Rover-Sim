#!/usr/bin/env python3
"""Quantitative Evaluation Harness for SLAM Trajectory Error (ATE/RPE) & Slip Analysis.

Can evaluate:
  1. Recorded JSONL trajectories (ground truth vs wheel odom vs EKF/SLAM)
  2. Live ROS 2 run summary saved by headless CI verification.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any, Dict, List


def compute_ate_rpe(gt_xy: List[List[float]], est_xy: List[List[float]]) -> Dict[str, float]:
    n = min(len(gt_xy), len(est_xy))
    if n == 0:
        return {"samples": 0, "ate_rmse_m": 0.0, "ate_max_m": 0.0, "rpe_rmse_m": 0.0}

    errs = [math.hypot(gt_xy[i][0] - est_xy[i][0], gt_xy[i][1] - est_xy[i][1]) for i in range(n)]
    ate_rmse = math.sqrt(sum(e * e for e in errs) / n)
    ate_max = max(errs)

    rpe_sq = []
    for i in range(1, n):
        d_gt = math.hypot(gt_xy[i][0] - gt_xy[i - 1][0], gt_xy[i][1] - gt_xy[i - 1][1])
        d_est = math.hypot(est_xy[i][0] - est_xy[i - 1][0], est_xy[i][1] - est_xy[i - 1][1])
        rpe_sq.append((d_gt - d_est) ** 2)
    rpe_rmse = math.sqrt(sum(rpe_sq) / len(rpe_sq)) if rpe_sq else 0.0

    return {
        "samples": n,
        "ate_rmse_m": round(ate_rmse, 4),
        "ate_max_m": round(ate_max, 4),
        "rpe_rmse_m": round(rpe_rmse, 4),
    }


def evaluate_log(log_path: Path) -> Dict[str, Any]:
    rows = [json.loads(line) for line in log_path.read_text(encoding="utf-8").splitlines() if line.strip()]
    gt_xy = [r["gt_xy"] for r in rows if "gt_xy" in r]
    wheel_xy = [r["wheel_xy"] for r in rows if "wheel_xy" in r]
    ekf_xy = [r["ekf_xy"] for r in rows if "ekf_xy" in r]
    slips = [float(r.get("longitudinal_slip", 0.0)) for r in rows]

    report = {
        "total_samples": len(rows),
        "wheel_odom_metrics": compute_ate_rpe(gt_xy, wheel_xy),
        "ekf_fusion_metrics": compute_ate_rpe(gt_xy, ekf_xy) if ekf_xy else None,
        "slip_summary": {
            "mean_slip": round(sum(slips) / len(slips), 4) if slips else 0.0,
            "max_slip": round(max(slips), 4) if slips else 0.0,
            "slip_events_gt_20pct": sum(1 for s in slips if s >= 0.20),
        },
    }
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description="Evaluate SLAM/Odom ATE/RPE and oil-water slip")
    parser.add_argument("--log", required=True, help="Path to JSONL evaluation log")
    args = parser.parse_args()
    print(json.dumps(evaluate_log(Path(args.log)), indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
