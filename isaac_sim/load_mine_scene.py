#!/usr/bin/env python3
"""Load Generated Mine Scenario & Hazards GT into NVIDIA Isaac Sim (RTX).

Reads a scenario's *_hazards_gt.json (produced by lunqu_mine_world) together with
the converted lunqu_rover.usd and creates corresponding low-friction RTX PBR
oil/water patches, rockfall boulders, and hazard reference prims inside Isaac Sim.

Run with Isaac Sim's python.sh on an RTX GPU workstation:
  ~/.local/share/ov/pkg/isaac-sim-4.5.0/python.sh isaac_sim/load_mine_scene.py \
    --gt ros2_ws/src/lunqu_mine_world/worlds/disaster_multimodal_hazards_gt.json \
    --rover-usd isaac_sim/assets/lunqu_rover.usd
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path


def main() -> None:
    parser = argparse.ArgumentParser(description="Load Lunqu Mine Scenario into NVIDIA Isaac Sim")
    parser.add_argument("--gt", required=True, help="Path to *_hazards_gt.json")
    parser.add_argument("--rover-usd", default="isaac_sim/assets/lunqu_rover.usd", help="Path to lunqu_rover.usd")
    parser.add_argument("--headless", action="store_true")
    args = parser.parse_args()

    manifest = json.loads(Path(args.gt).read_text(encoding="utf-8"))

    try:
        from isaacsim import SimulationApp
    except ImportError as exc:
        raise SystemExit(
            f"Parsed scenario '{manifest['scenario']}' successfully "
            f"(oil/water={len(manifest['hazards']['oil_water_zones'])}, "
            f"boulders={len(manifest['hazards']['boulders'])}).\n"
            "Execute this script with NVIDIA Isaac Sim's python.sh on an RTX GPU workstation to spawn in 3D."
        ) from exc

    sim_app = SimulationApp({"headless": args.headless})
    import numpy as np
    from isaacsim.core.api import World
    from isaacsim.core.api.materials import PhysicsMaterial
    from isaacsim.core.api.objects import FixedCuboid
    from isaacsim.core.utils.stage import add_reference_to_stage

    world = World(stage_units_in_meters=1.0)
    world.scene.add_default_ground_plane()

    # 1. Spawn Lunqu Rover USD
    rover_usd = Path(args.rover_usd).resolve()
    if rover_usd.exists():
        add_reference_to_stage(usd_path=str(rover_usd), prim_path="/World/LunquRover")

    # 2. Spawn Oil/Water Low-Friction Patches
    for i, wz in enumerate(manifest["hazards"].get("oil_water_zones", [])):
        mu = float(wz.get("mu", 0.14))
        mat = PhysicsMaterial(
            prim_path=f"/World/Materials/OilWaterMat_{i}",
            static_friction=mu,
            dynamic_friction=mu * 0.85,
            restitution=0.0,
        )
        world.scene.add(FixedCuboid(
            prim_path=f"/World/Hazards/OilWater_{i}",
            name=f"oil_water_{i}",
            position=np.array([wz["x"], wz["y"], 0.002]),
            scale=np.array([wz["length"], wz["width"], 0.004]),
            color=np.array([0.05, 0.08, 0.10]),
            physics_material=mat,
        ))

    # 3. Spawn Rockfall Boulders
    for i, rk in enumerate(manifest["hazards"].get("boulders", [])):
        world.scene.add(FixedCuboid(
            prim_path=f"/World/Hazards/Boulder_{i}",
            name=f"boulder_{i}",
            position=np.array([rk["x"], rk["y"], rk["sz"] * 0.5]),
            scale=np.array([rk["sx"], rk["sy"], rk["sz"]]),
            color=np.array([0.28, 0.26, 0.24]),
        ))

    world.reset()
    print(f"[Isaac Sim] Loaded mine scenario '{manifest['scenario']}' successfully.")
    if not args.headless:
        while sim_app.is_running():
            world.step(render=True)
    sim_app.close()


if __name__ == "__main__":
    main()
