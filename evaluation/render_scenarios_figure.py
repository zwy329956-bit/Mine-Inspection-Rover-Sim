#!/usr/bin/env python3
"""Render a clean 2D schematic overview of generated mine scenarios for docs & competition slides."""

from __future__ import annotations

import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.patches as mpatches
import matplotlib.pyplot as plt
import numpy as np
import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
WORLDS_DIR = REPO_ROOT / "ros2_ws/src/lunqu_mine_world/worlds"
OUT_PNG = REPO_ROOT / "docs/img/mine-scenarios-overview.png"


def load_pgm(pgm_path: Path, yaml_path: Path):
    meta = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    with open(pgm_path, "rb") as f:
        magic = f.readline().strip()
        assert magic == b"P5"
        line = f.readline()
        while line.startswith(b"#"):
            line = f.readline()
        w, h = map(int, line.split())
        _maxv = int(f.readline().strip())
        data = np.frombuffer(f.read(), dtype=np.uint8).reshape((h, w))
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    extent = [ox, ox + w * res, oy, oy + h * res]
    return data, extent


def plot_scenario(ax, name: str, title: str) -> None:
    pgm, extent = load_pgm(WORLDS_DIR / f"{name}_gt_map.pgm", WORLDS_DIR / f"{name}_gt_map.yaml")
    gt = json.loads((WORLDS_DIR / f"{name}_hazards_gt.json").read_text(encoding="utf-8"))
    hz = gt["hazards"]

    # Map background: light warm slate free space, dark charcoal walls/boulders
    ax.imshow(pgm, cmap="gray", origin="upper", extent=extent, vmin=0, vmax=255, alpha=0.92)

    # Oil / water patches
    for wz in hz.get("oil_water_zones", []):
        is_oil = "oil" in wz.get("fluid_type", "")
        color = "#1d4ed8" if not is_oil else "#7c3aed"
        rect = mpatches.Rectangle(
            (wz["x"] - wz["length"] / 2.0, wz["y"] - wz["width"] / 2.0),
            wz["length"], wz["width"],
            facecolor=color, edgecolor=color, alpha=0.38, linewidth=1.5,
        )
        ax.add_patch(rect)
        ax.text(wz["x"], wz["y"], f"{'Oil' if is_oil else 'Water'}\nmu={wz['mu']}",
                ha="center", va="center", fontsize=7.5, color="#111827", fontweight="bold")

    # Roof delamination zones
    for dz in hz.get("roof_delamination_zones", []):
        circ = mpatches.Circle((dz["x"], dz["y"]), dz["radius"] * 0.75,
                               facecolor="#f97316", edgecolor="#c2410c", alpha=0.22, linestyle="--", lw=1.4)
        ax.add_patch(circ)

    # Microseismic zones
    for sz in hz.get("microseismic_zones", []):
        circ = mpatches.Circle((sz["x"], sz["y"]), sz["radius"] * 0.75,
                               facecolor="none", edgecolor="#dc2626", linestyle=":", lw=1.8)
        ax.add_patch(circ)
        ax.plot(sz["x"], sz["y"], marker="*", color="#dc2626", markersize=9)

    # Cracks
    for ck in hz.get("cracks", []):
        ax.plot(ck["x"], ck["y"], marker="x", color="#b91c1c", markersize=7, markeredgewidth=2.0)

    # Boulders highlighted in amber border
    for rk in hz.get("boulders", []):
        rect = mpatches.Rectangle(
            (rk["x"] - rk["sx"] / 2.0, rk["y"] - rk["sy"] / 2.0),
            rk["sx"], rk["sy"],
            facecolor="#78350f", edgecolor="#f59e0b", alpha=0.85, lw=1.3,
        )
        ax.add_patch(rect)

    # Patrol waypoints
    wps = gt.get("waypoints", [])
    if wps:
        wx = [w["x"] for w in wps]
        wy = [w["y"] for w in wps]
        ax.plot(wx, wy, "--o", color="#059669", lw=1.6, markersize=4.5, label="Inspection Path")
        ax.plot(wx[0], wy[0], "s", color="#10b981", markersize=7.5)

    ax.set_title(title, fontsize=11, fontweight="bold", pad=8)
    ax.set_xlabel("X (m)", fontsize=9)
    ax.set_ylabel("Y (m)", fontsize=9)
    ax.set_aspect("equal")
    ax.set_ylim(-2.4, max(extent[3], 8.5) + 0.4)
    ax.grid(True, linestyle=":", alpha=0.35)


def main() -> None:
    OUT_PNG.parent.mkdir(parents=True, exist_ok=True)
    fig, axes = plt.subplots(1, 2, figsize=(13.5, 5.6), dpi=180)
    fig.patch.set_facecolor("#faf8f5")

    plot_scenario(axes[0], "complex_oil_rock", "Scenario A: complex_oil_rock (SLAM + Nav2 Avoidance)")
    plot_scenario(axes[1], "disaster_multimodal", "Scenario B: disaster_multimodal (Coupled Agent Skills)")

    legend_handles = [
        mpatches.Patch(facecolor="#7c3aed", alpha=0.45, label="Oil-Water Slick (mu=0.10-0.13)"),
        mpatches.Patch(facecolor="#1d4ed8", alpha=0.45, label="Mine Water Pool (mu=0.18-0.21)"),
        mpatches.Patch(facecolor="#78350f", edgecolor="#f59e0b", label="Rockfall Boulder (Nav2 Obstacle)"),
        mpatches.Patch(facecolor="#f97316", alpha=0.30, edgecolor="#c2410c", linestyle="--", label="Roof Delamination Zone"),
        plt.Line2D([0], [0], marker="*", color="#dc2626", linestyle=":", lw=1.6, markersize=8, label="Microseismic Epicenter"),
        plt.Line2D([0], [0], marker="x", color="#b91c1c", linestyle="None", markersize=7, markeredgewidth=2, label="Roof / Rib Crack"),
        plt.Line2D([0], [0], marker="o", color="#059669", linestyle="--", lw=1.6, markersize=5, label="Nominal Inspection Path"),
    ]
    fig.legend(handles=legend_handles, loc="lower center", ncol=4, fontsize=8.5, frameon=True, facecolor="white")
    fig.suptitle("Lunqu Mine Inspection Rover — Procedural Complex Mine Roadway & Multi-Hazard Benchmarks",
                 fontsize=13, fontweight="bold", y=0.98)
    plt.tight_layout(rect=[0, 0.13, 1, 0.93])
    fig.savefig(OUT_PNG)
    print(f"Saved scenario overview figure -> {OUT_PNG}")


if __name__ == "__main__":
    main()
