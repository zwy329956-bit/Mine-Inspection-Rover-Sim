#!/usr/bin/env python3
"""Procedural Complex Coal-Mine Roadway & Multi-Hazard World Generator.

Generates:
  1. Gazebo Harmonic SDF world (<name>.sdf) with:
     - Multi-segment arched mine roadways (straight, L-turn, T-junction)
     - Steel arch support ribs (providing rich 2D/3D LiDAR features)
     - Physical rockfall boulders (Nav2 avoidance) & rough gravel bumps (chassis pitch/roll)
     - Physical low-friction oil/water accumulation zones (mu=0.10-0.25 -> real wheel slip!)
     - Visual roof/sidewall crack strips & roof delamination sag panels
     - Low-light underground lamps + optional coal-dust fog
  2. Ground-truth hazard manifest (<name>_hazards_gt.json) consumed by lunqu_hazards,
     lunqu_agent, isaac_sim, and quantitative evaluation scripts.
  3. Ground-truth 2D occupancy grid (<name>_gt_map.pgm + .yaml) for SLAM benchmarking.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import random
from pathlib import Path
from typing import Any, Dict, List, Tuple

import yaml


def _box_model_sdf(
    name: str,
    x: float,
    y: float,
    z: float,
    sx: float,
    sy: float,
    sz: float,
    rgba: Tuple[float, float, float, float],
    yaw: float = 0.0,
    roll: float = 0.0,
    pitch: float = 0.0,
    static: bool = True,
    mu: float = 0.85,
    mu2: float = 0.85,
    slip1: float = 0.0,
    slip2: float = 0.0,
    specular: Tuple[float, float, float, float] = (0.12, 0.12, 0.12, 1.0),
    collision: bool = True,
    mass: float = 5.0,
) -> str:
    r, g, b, a = rgba
    sr, sg, sb, sa = specular
    coll_block = ""
    if collision:
        coll_block = f"""
      <collision name="col">
        <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
        <surface>
          <friction>
            <ode>
              <mu>{mu:.4f}</mu>
              <mu2>{mu2:.4f}</mu2>
              <slip1>{slip1:.4f}</slip1>
              <slip2>{slip2:.4f}</slip2>
            </ode>
          </friction>
        </surface>
      </collision>"""
    inertial_block = ""
    if not static:
        ixx = mass * (sy * sy + sz * sz) / 12.0
        iyy = mass * (sx * sx + sz * sz) / 12.0
        izz = mass * (sx * sx + sy * sy) / 12.0
        inertial_block = f"""
      <inertial>
        <mass>{mass:.3f}</mass>
        <inertia>
          <ixx>{ixx:.5f}</ixx><iyy>{iyy:.5f}</iyy><izz>{izz:.5f}</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia>
      </inertial>"""
    return f"""  <model name="{name}">
    <static>{"true" if static else "false"}</static>
    <pose>{x:.4f} {y:.4f} {z:.4f} {roll:.4f} {pitch:.4f} {yaw:.4f}</pose>
    <link name="link">{inertial_block}{coll_block}
      <visual name="vis">
        <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
        <material>
          <ambient>{r*0.6:.3f} {g*0.6:.3f} {b*0.6:.3f} {a:.3f}</ambient>
          <diffuse>{r:.3f} {g:.3f} {b:.3f} {a:.3f}</diffuse>
          <specular>{sr:.3f} {sg:.3f} {sb:.3f} {sa:.3f}</specular>
        </material>
      </visual>
    </link>
  </model>"""


def _cyl_model_sdf(
    name: str,
    x: float,
    y: float,
    z: float,
    radius: float,
    length: float,
    rgba: Tuple[float, float, float, float],
    yaw: float = 0.0,
    roll: float = 0.0,
    pitch: float = 0.0,
    mu: float = 0.85,
    mu2: float = 0.85,
    slip1: float = 0.0,
    slip2: float = 0.0,
    specular: Tuple[float, float, float, float] = (0.15, 0.15, 0.15, 1.0),
    collision: bool = True,
) -> str:
    r, g, b, a = rgba
    sr, sg, sb, sa = specular
    coll_block = ""
    if collision:
        coll_block = f"""
      <collision name="col">
        <geometry><cylinder><radius>{radius:.4f}</radius><length>{length:.4f}</length></cylinder></geometry>
        <surface>
          <friction>
            <ode>
              <mu>{mu:.4f}</mu>
              <mu2>{mu2:.4f}</mu2>
              <slip1>{slip1:.4f}</slip1>
              <slip2>{slip2:.4f}</slip2>
            </ode>
          </friction>
        </surface>
      </collision>"""
    return f"""  <model name="{name}">
    <static>true</static>
    <pose>{x:.4f} {y:.4f} {z:.4f} {roll:.4f} {pitch:.4f} {yaw:.4f}</pose>
    <link name="link">{coll_block}
      <visual name="vis">
        <geometry><cylinder><radius>{radius:.4f}</radius><length>{length:.4f}</length></cylinder></geometry>
        <material>
          <ambient>{r*0.5:.3f} {g*0.5:.3f} {b*0.5:.3f} {a:.3f}</ambient>
          <diffuse>{r:.3f} {g:.3f} {b:.3f} {a:.3f}</diffuse>
          <specular>{sr:.3f} {sg:.3f} {sb:.3f} {sa:.3f}</specular>
        </material>
      </visual>
    </link>
  </model>"""


def _point_light_sdf(name: str, x: float, y: float, z: float, intensity: float = 0.75) -> str:
    c = max(0.15, min(1.0, intensity))
    return f"""  <light name="{name}" type="point">
    <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>
    <diffuse>{c:.2f} {c*0.92:.2f} {c*0.76:.2f} 1</diffuse>
    <specular>{c*0.4:.2f} {c*0.38:.2f} {c*0.32:.2f} 1</specular>
    <attenuation>
      <range>6.5</range>
      <constant>0.35</constant>
      <linear>0.18</linear>
      <quadratic>0.06</quadratic>
    </attenuation>
    <cast_shadows>false</cast_shadows>
  </light>"""


def build_corridor_segment(
    seg: Dict[str, Any],
    seg_idx: int,
    rng: random.Random,
    occ_boxes: List[Tuple[float, float, float, float, float]],
) -> Tuple[List[str], List[str]]:
    """Build walls, steel arch ribs, rough coal seam protrusions, roof, and mine lamps."""
    models: List[str] = []
    lights: List[str] = []

    x0, y0 = float(seg["start"][0]), float(seg["start"][1])
    x1, y1 = float(seg["end"][0]), float(seg["end"][1])
    width = float(seg.get("width", 1.8))
    height = float(seg.get("height", 1.6))
    wall_t = float(seg.get("wall_thickness", 0.18))
    rib_spacing = float(seg.get("rib_spacing", 1.6))
    lamp_spacing = float(seg.get("lamp_spacing", 3.5))
    lamp_intensity = float(seg.get("lamp_intensity", 0.65))
    open_left = bool(seg.get("open_left", False))
    open_right = bool(seg.get("open_right", False))
    cap_start = bool(seg.get("cap_start", False))
    cap_end = bool(seg.get("cap_end", False))

    dx, dy = x1 - x0, y1 - y0
    length = math.hypot(dx, dy)
    yaw = math.atan2(dy, dx)
    cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
    nx, ny = -math.sin(yaw), math.cos(yaw)  # left normal

    coal_rgba = (0.16, 0.15, 0.14, 1.0)
    roof_rgba = (0.20, 0.19, 0.18, 1.0)
    steel_rgba = (0.34, 0.37, 0.40, 1.0)

    half_w = width / 2.0 + wall_t / 2.0
    if not open_left:
        lx, ly = cx + nx * half_w, cy + ny * half_w
        models.append(_box_model_sdf(
            f"seg{seg_idx}_wall_left", lx, ly, height / 2.0,
            length, wall_t, height, coal_rgba, yaw=yaw
        ))
        occ_boxes.append((lx, ly, length, wall_t, yaw))

    if not open_right:
        rx, ry = cx - nx * half_w, cy - ny * half_w
        models.append(_box_model_sdf(
            f"seg{seg_idx}_wall_right", rx, ry, height / 2.0,
            length, wall_t, height, coal_rgba, yaw=yaw
        ))
        occ_boxes.append((rx, ry, length, wall_t, yaw))

    if cap_start:
        models.append(_box_model_sdf(
            f"seg{seg_idx}_cap_start", x0, y0, height / 2.0,
            wall_t, width + 2 * wall_t, height, coal_rgba, yaw=yaw
        ))
        occ_boxes.append((x0, y0, wall_t, width + 2 * wall_t, yaw))

    if cap_end:
        models.append(_box_model_sdf(
            f"seg{seg_idx}_cap_end", x1, y1, height / 2.0,
            wall_t, width + 2 * wall_t, height, coal_rgba, yaw=yaw
        ))
        occ_boxes.append((x1, y1, wall_t, width + 2 * wall_t, yaw))

    # Sloped arched roof (left haunch, crown, right haunch)
    models.append(_box_model_sdf(
        f"seg{seg_idx}_roof_crown", cx, cy, height + 0.08,
        length, width * 0.72, 0.14, roof_rgba, yaw=yaw
    ))
    haunch_off = width * 0.39
    models.append(_box_model_sdf(
        f"seg{seg_idx}_roof_haunch_l", cx + nx * haunch_off, cy + ny * haunch_off, height - 0.05,
        length, width * 0.34, 0.12, roof_rgba, yaw=yaw, roll=0.45
    ))
    models.append(_box_model_sdf(
        f"seg{seg_idx}_roof_haunch_r", cx - nx * haunch_off, cy - ny * haunch_off, height - 0.05,
        length, width * 0.34, 0.12, roof_rgba, yaw=yaw, roll=-0.45
    ))

    # Steel U-arch support ribs (add real geometric landmarks to prevent straight-corridor SLAM degeneracy!)
    n_ribs = max(1, int(length / rib_spacing))
    for i in range(1, n_ribs):
        frac = i / float(n_ribs)
        px = x0 + dx * frac
        py = y0 + dy * frac
        # Slight irregular rock rib protrusion for realistic scan texture
        jitter_l = rng.uniform(0.0, 0.05)
        jitter_r = rng.uniform(0.0, 0.05)
        if not open_left:
            plx = px + nx * (width / 2.0 - 0.045 - jitter_l * 0.5)
            ply = py + ny * (width / 2.0 - 0.045 - jitter_l * 0.5)
            models.append(_box_model_sdf(
                f"seg{seg_idx}_rib_{i}_l", plx, ply, height * 0.48,
                0.09, 0.09 + jitter_l, height * 0.96, steel_rgba, yaw=yaw
            ))
            occ_boxes.append((plx, ply, 0.09, 0.09 + jitter_l, yaw))
        if not open_right:
            prx = px - nx * (width / 2.0 - 0.045 - jitter_r * 0.5)
            pry = py - ny * (width / 2.0 - 0.045 - jitter_r * 0.5)
            models.append(_box_model_sdf(
                f"seg{seg_idx}_rib_{i}_r", prx, pry, height * 0.48,
                0.09, 0.09 + jitter_r, height * 0.96, steel_rgba, yaw=yaw
            ))
            occ_boxes.append((prx, pry, 0.09, 0.09 + jitter_r, yaw))
        models.append(_box_model_sdf(
            f"seg{seg_idx}_rib_{i}_top", px, py, height - 0.03,
            0.09, width, 0.08, steel_rgba, yaw=yaw, collision=False
        ))

    # Underground tunnel ceiling explosion-proof lamps (fixture housing + point light)
    n_lamps = max(1, int(length / lamp_spacing))
    for i in range(n_lamps):
        frac = (i + 0.5) / float(n_lamps)
        lx = x0 + dx * frac
        ly = y0 + dy * frac
        lights.append(_point_light_sdf(f"seg{seg_idx}_lamp_{i}", lx, ly, height - 0.14, lamp_intensity))
        models.append(_box_model_sdf(
            f"seg{seg_idx}_lamp_housing_{i}", lx, ly, height - 0.08,
            0.22, 0.10, 0.05, (0.98, 0.90, 0.62, 0.95), yaw=yaw, collision=False
        ))

    # Signature Coal-Mine Roadway Fixtures (visual-only -> zero physics overhead!)
    # 1. Right-rib 4-color utility pipelines (Red=fire/grout, Blue=compressed air, Green=drainage, White=water)
    #    Directly mirrors the real simulated mine rib wall in xunjianending/docs/img/robot-prototype.jpg
    if not open_right and length >= 2.0:
        pipe_specs = [
            ("red",   (0.78, 0.14, 0.14, 1.0), 1.08),
            ("blue",  (0.14, 0.36, 0.78, 1.0), 0.98),
            ("green", (0.14, 0.58, 0.28, 1.0), 0.88),
            ("white", (0.86, 0.86, 0.84, 1.0), 0.78),
        ]
        pipe_off = width / 2.0 - 0.055
        px_pipe, py_pipe = cx - nx * pipe_off, cy - ny * pipe_off
        for pname, prgba, pz in pipe_specs:
            models.append(_cyl_model_sdf(
                f"seg{seg_idx}_pipe_{pname}", px_pipe, py_pipe, pz,
                radius=0.022, length=length * 0.96, rgba=prgba,
                yaw=yaw, pitch=math.pi / 2.0, collision=False
            ))

        # Roadside mine drainage gutter along right rib foot
        gutter_off = width / 2.0 - 0.10
        models.append(_box_model_sdf(
            f"seg{seg_idx}_drain_gutter", cx - nx * gutter_off, cy - ny * gutter_off, 0.002,
            length * 0.98, 0.14, 0.004, (0.06, 0.10, 0.13, 0.85),
            yaw=yaw, specular=(0.55, 0.60, 0.65, 1.0), collision=False
        ))

    # 2. Left-shoulder yellow flexible mine ventilation duct (矿用局部通风风筒)
    if not open_left and length >= 2.0:
        duct_off = width / 2.0 - 0.18
        models.append(_cyl_model_sdf(
            f"seg{seg_idx}_vent_duct", cx + nx * duct_off, cy + ny * duct_off, height - 0.28,
            radius=0.11, length=length * 0.96, rgba=(0.86, 0.68, 0.12, 1.0),
            yaw=yaw, pitch=math.pi / 2.0, collision=False
        ))

    return models, lights


def write_gt_pgm(
    occ_boxes: List[Tuple[float, float, float, float, float]],
    out_pgm: Path,
    out_yaml: Path,
    resolution: float = 0.02,
    pad_m: float = 1.0,
) -> None:
    """Rasterize static wall & boulder bounding boxes into a ROS 2 PGM+YAML ground-truth map."""
    if not occ_boxes:
        return
    xs, ys = [], []
    for cx, cy, sx, sy, yaw in occ_boxes:
        rad = 0.5 * math.hypot(sx, sy)
        xs.extend([cx - rad, cx + rad])
        ys.extend([cy - rad, cy + rad])
    min_x, max_x = min(xs) - pad_m, max(xs) + pad_m
    min_y, max_y = min(ys) - pad_m, max(ys) + pad_m

    w = max(10, int(math.ceil((max_x - min_x) / resolution)))
    h = max(10, int(math.ceil((max_y - min_y) / resolution)))
    grid = bytearray([254] * (w * h))  # 254 = free, 0 = occupied

    for cx, cy, sx, sy, yaw in occ_boxes:
        c, s = math.cos(-yaw), math.sin(-yaw)
        rad = 0.5 * math.hypot(sx, sy)
        ix0 = max(0, int((cx - rad - min_x) / resolution))
        ix1 = min(w - 1, int((cx + rad - min_x) / resolution))
        iy0 = max(0, int((cy - rad - min_y) / resolution))
        iy1 = min(h - 1, int((cy + rad - min_y) / resolution))
        hsx, hsy = sx * 0.5, sy * 0.5
        for iy in range(iy0, iy1 + 1):
            wy = min_y + (iy + 0.5) * resolution
            row_idx = (h - 1 - iy) * w
            for ix in range(ix0, ix1 + 1):
                wx = min_x + (ix + 0.5) * resolution
                dx, dy = wx - cx, wy - cy
                lx = c * dx - s * dy
                ly = s * dx + c * dy
                if abs(lx) <= hsx and abs(ly) <= hsy:
                    grid[row_idx + ix] = 0

    with open(out_pgm, "wb") as f:
        f.write(f"P5\n{w} {h}\n255\n".encode("ascii"))
        f.write(grid)

    meta = {
        "image": out_pgm.name,
        "mode": "trinary",
        "resolution": resolution,
        "origin": [round(min_x, 4), round(min_y, 4), 0.0],
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.25,
    }
    with open(out_yaml, "w", encoding="utf-8") as f:
        yaml.safe_dump(meta, f, sort_keys=False)


def generate_world(scenario_path: Path, out_dir: Path) -> Dict[str, Any]:
    with open(scenario_path, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    name = cfg["name"]
    seed = int(cfg.get("seed", 42))
    rng = random.Random(seed)
    out_dir.mkdir(parents=True, exist_ok=True)

    models: List[str] = []
    lights: List[str] = []
    occ_boxes: List[Tuple[float, float, float, float, float]] = []

    # 1. Base dry mine floor (high baseline friction mu=0.90)
    floor_cfg = cfg.get("floor", {})
    floor_mu = float(floor_cfg.get("mu", 0.90))
    models.append(f"""  <model name="mine_floor_ground">
    <static>true</static>
    <pose>0 0 -0.05 0 0 0</pose>
    <link name="link">
      <collision name="col">
        <geometry><box><size>80 80 0.1</size></box></geometry>
        <surface>
          <friction>
            <ode><mu>{floor_mu:.3f}</mu><mu2>{floor_mu:.3f}</mu2></ode>
          </friction>
        </surface>
      </collision>
      <visual name="vis">
        <geometry><box><size>80 80 0.1</size></box></geometry>
        <material>
          <ambient>0.14 0.13 0.12 1</ambient>
          <diffuse>0.22 0.20 0.18 1</diffuse>
          <specular>0.08 0.08 0.08 1</specular>
        </material>
      </visual>
    </link>
  </model>""")

    # 2. Roadway segments
    for idx, seg in enumerate(cfg.get("corridors", [])):
        seg_models, seg_lights = build_corridor_segment(seg, idx, rng, occ_boxes)
        models.extend(seg_models)
        lights.extend(seg_lights)

    # 3. Oil / Water accumulation patches (low friction physical collision + glossy reflective look)
    oil_water_gt: List[Dict[str, Any]] = []
    for idx, patch in enumerate(cfg.get("oil_water_zones", [])):
        px, py = float(patch["x"]), float(patch["y"])
        sx = float(patch.get("length", 1.2))
        sy = float(patch.get("width", 0.8))
        yaw = float(patch.get("yaw", 0.0))
        fluid = str(patch.get("fluid_type", "oil_water"))
        mu = float(patch.get("mu", 0.12 if "oil" in fluid else 0.22))
        mu2 = float(patch.get("mu2", mu * 0.85))
        slip = float(patch.get("slip", 0.35 if "oil" in fluid else 0.20))

        # Dark oily rainbow/sheen vs muddy mine water tint
        if fluid == "oil_water":
            rgba = (0.05, 0.08, 0.10, 0.88)
            spec = (0.85, 0.90, 0.95, 1.0)
        else:
            rgba = (0.09, 0.16, 0.22, 0.82)
            spec = (0.70, 0.78, 0.88, 1.0)

        # Ultra-thin 0.2 mm liquid film so 32.5 mm wheels smoothly enter low-mu oil/water without snagging a vertical curb
        models.append(_box_model_sdf(
            f"oil_water_patch_{idx}", px, py, 0.0001, sx, sy, 0.0002,
            rgba=rgba, yaw=yaw, static=True, mu=mu, mu2=mu2,
            slip1=slip, slip2=slip, specular=spec, collision=True
        ))
        oil_water_gt.append({
            "id": patch.get("id", f"water_{idx}"),
            "type": "water_oil_inrush",
            "fluid_type": fluid,
            "x": px,
            "y": py,
            "length": sx,
            "width": sy,
            "yaw": yaw,
            "radius": 0.5 * math.hypot(sx, sy),
            "mu": mu,
            "inflow_lpm": float(patch.get("inflow_lpm", 8.5 if fluid == "water" else 4.2)),
            "conductivity_us_cm": float(patch.get("conductivity_us_cm", 1450.0)),
            "specular_index": float(patch.get("specular_index", 0.82 if "oil" in fluid else 0.68)),
        })

    # 4. Rockfall boulders (impassable obstacles for Nav2) & Gravel clusters (rough terrain)
    rock_gt: List[Dict[str, Any]] = []
    for idx, rock in enumerate(cfg.get("boulders", [])):
        rx, ry = float(rock["x"]), float(rock["y"])
        sx = float(rock.get("sx", 0.28))
        sy = float(rock.get("sy", 0.24))
        sz = float(rock.get("sz", 0.30))
        yaw = float(rock.get("yaw", rng.uniform(0, math.pi)))
        rgba = (0.28, 0.26, 0.24, 1.0)
        models.append(_box_model_sdf(
            f"rockfall_boulder_{idx}", rx, ry, sz * 0.45,
            sx, sy, sz, rgba=rgba, yaw=yaw,
            roll=rng.uniform(-0.15, 0.15), pitch=rng.uniform(-0.15, 0.15),
            static=True, mu=0.92, mu2=0.92
        ))
        occ_boxes.append((rx, ry, sx, sy, yaw))
        rock_gt.append({
            "id": rock.get("id", f"boulder_{idx}"),
            "category": "impassable_boulder",
            "x": rx, "y": ry, "sx": sx, "sy": sy, "sz": sz,
            "radius": 0.5 * math.hypot(sx, sy),
        })

    gravel_idx = 0
    for cluster in cfg.get("gravel_clusters", []):
        cx, cy = float(cluster["x"]), float(cluster["y"])
        rad = float(cluster.get("radius", 0.5))
        count = int(cluster.get("count", 10))
        max_h = float(cluster.get("max_height", 0.024))
        for _ in range(count):
            ang = rng.uniform(0, 2 * math.pi)
            dist = rad * math.sqrt(rng.uniform(0, 1))
            gx = cx + dist * math.cos(ang)
            gy = cy + dist * math.sin(ang)
            gsx = rng.uniform(0.035, 0.085)
            gsy = rng.uniform(0.035, 0.075)
            gsz = rng.uniform(0.010, max_h)
            models.append(_box_model_sdf(
                f"gravel_{gravel_idx}", gx, gy, gsz * 0.45,
                gsx, gsy, gsz, rgba=(0.32, 0.30, 0.27, 1.0),
                yaw=rng.uniform(0, math.pi), static=True, mu=0.75, mu2=0.75
            ))
            gravel_idx += 1

    # 5. Roof Delamination zones (顶板离层)
    delam_gt: List[Dict[str, Any]] = []
    for idx, dz in enumerate(cfg.get("roof_delamination_zones", [])):
        dx, dy = float(dz["x"]), float(dz["y"])
        roof_h = float(dz.get("roof_height", 1.6))
        sag_m = float(dz.get("separation_mm", 42.0)) / 1000.0
        # Sagged roof slab visual + coal-mine tri-color roof delamination indicator (顶板离层指示仪)
        models.append(_box_model_sdf(
            f"roof_delam_slab_{idx}", dx, dy, roof_h - 0.06 - sag_m,
            float(dz.get("length", 0.9)), float(dz.get("width", 0.8)), 0.05,
            rgba=(0.55, 0.25, 0.16, 1.0), pitch=0.06, static=True, collision=False
        ))
        sep_mm = float(dz.get("separation_mm", 42.0))
        ind_rgba = (0.88, 0.15, 0.15, 1.0) if sep_mm >= 50.0 else (0.95, 0.75, 0.12, 1.0)
        models.append(_cyl_model_sdf(
            f"roof_delam_indicator_{idx}", dx, dy, roof_h - 0.18 - sag_m,
            radius=0.018, length=0.18, rgba=ind_rgba, collision=False
        ))
        delam_gt.append({
            "id": dz.get("id", f"delam_{idx}"),
            "type": "roof_delamination",
            "x": dx, "y": dy,
            "radius": float(dz.get("radius", 1.2)),
            "separation_mm": float(dz.get("separation_mm", 42.0)),
            "rate_mm_per_hr": float(dz.get("rate_mm_per_hr", 4.5)),
            "anchor_tension_kn": float(dz.get("anchor_tension_kn", 138.0)),
        })

    # 6. Roof & Sidewall Cracks (裂缝视觉标记 + 真值)
    crack_gt: List[Dict[str, Any]] = []
    for idx, ck in enumerate(cfg.get("cracks", [])):
        cx, cy = float(ck["x"]), float(ck["y"])
        surface = str(ck.get("surface", "roof"))  # roof or right_wall
        length = float(ck.get("length_m", 0.45))
        width_mm = float(ck.get("width_mm", 4.2))
        vis_w = max(0.015, width_mm / 1000.0 * 3.0)  # slightly widened for sim cam visibility
        if surface == "roof":
            cz = float(ck.get("z", 1.57))
            models.append(_box_model_sdf(
                f"crack_marker_{idx}", cx, cy, cz,
                length, vis_w, 0.008, rgba=(0.02, 0.02, 0.02, 1.0),
                yaw=float(ck.get("yaw", 0.25)), static=True, collision=False
            ))
        else:
            cz = float(ck.get("z", 0.45))
            models.append(_box_model_sdf(
                f"crack_marker_{idx}", cx, cy, cz,
                length, 0.008, vis_w, rgba=(0.02, 0.02, 0.02, 1.0),
                yaw=float(ck.get("yaw", 0.0)), pitch=0.3, static=True, collision=False
            ))
        crack_gt.append({
            "id": ck.get("id", f"crack_{idx}"),
            "type": "crack",
            "surface": surface,
            "x": cx, "y": cy, "z": cz,
            "radius": float(ck.get("detect_radius", 0.9)),
            "width_mm": width_mm,
            "length_m": length,
            "growth_mm_per_day": float(ck.get("growth_mm_per_day", 0.8)),
        })

    # 7. Microseismic source zones (微震源)
    seismic_gt: List[Dict[str, Any]] = []
    for idx, ms in enumerate(cfg.get("microseismic_zones", [])):
        seismic_gt.append({
            "id": ms.get("id", f"seismic_{idx}"),
            "type": "microseismic",
            "x": float(ms["x"]),
            "y": float(ms["y"]),
            "radius": float(ms.get("radius", 2.0)),
            "energy_j": float(ms.get("energy_j", 1200.0)),
            "peak_freq_hz": float(ms.get("peak_freq_hz", 38.0)),
            "event_rate_per_min": float(ms.get("event_rate_per_min", 6.5)),
            "b_value": float(ms.get("b_value", 0.62)),
        })

    # Ambient atmosphere & coal-dust fog
    env_cfg = cfg.get("environment", {})
    ambient = float(env_cfg.get("ambient", 0.18))
    fog_cfg = env_cfg.get("fog", {})
    fog_xml = ""
    if fog_cfg.get("enabled", False):
        fog_xml = f"""      <fog>
        <color>0.12 0.11 0.10 1.0</color>
        <type>linear</type>
        <start>{float(fog_cfg.get("start_m", 2.0)):.2f}</start>
        <end>{float(fog_cfg.get("end_m", 10.0)):.2f}</end>
        <density>{float(fog_cfg.get("density", 0.12)):.3f}</density>
      </fog>"""

    sdf_xml = f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="{name}">
    <physics name="mine_physics" type="dart">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <scene>
      <ambient>{ambient:.2f} {ambient:.2f} {ambient*0.95:.2f} 1</ambient>
      <background>0.04 0.04 0.045 1</background>
      <shadows>true</shadows>
{fog_xml}
    </scene>

{chr(10).join(lights)}

{chr(10).join(models)}
  </world>
</sdf>
"""

    sdf_path = out_dir / f"{name}.sdf"
    gt_json_path = out_dir / f"{name}_hazards_gt.json"
    gt_pgm_path = out_dir / f"{name}_gt_map.pgm"
    gt_yaml_path = out_dir / f"{name}_gt_map.yaml"

    sdf_path.write_text(sdf_xml, encoding="utf-8")

    manifest = {
        "scenario": name,
        "description": cfg.get("description", ""),
        "spawn_pose": cfg.get("spawn_pose", {"x": 0.5, "y": 0.0, "z": 0.02, "yaw": 0.0}),
        "waypoints": cfg.get("waypoints", []),
        "hazards": {
            "oil_water_zones": oil_water_gt,
            "boulders": rock_gt,
            "roof_delamination_zones": delam_gt,
            "cracks": crack_gt,
            "microseismic_zones": seismic_gt,
        },
    }
    gt_json_path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False), encoding="utf-8")
    write_gt_pgm(occ_boxes, gt_pgm_path, gt_yaml_path)

    return {
        "sdf": str(sdf_path),
        "hazards_gt": str(gt_json_path),
        "gt_map_pgm": str(gt_pgm_path),
        "gt_map_yaml": str(gt_yaml_path),
        "counts": {
            "oil_water": len(oil_water_gt),
            "boulders": len(rock_gt),
            "gravel_pieces": gravel_idx,
            "roof_delamination": len(delam_gt),
            "cracks": len(crack_gt),
            "microseismic": len(seismic_gt),
        },
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate Lunqu complex mine SDF world & ground truth")
    parser.add_argument("--scenario", required=True, help="Path to scenario YAML file")
    parser.add_argument("--out-dir", required=True, help="Output directory for SDF & GT artifacts")
    args = parser.parse_args()

    res = generate_world(Path(args.scenario), Path(args.out_dir))
    print(json.dumps(res, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
