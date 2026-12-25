#!/usr/bin/env python3
"""Convert Lunqu URDF (lunqu_description) to NVIDIA Isaac Sim USD Asset.

Usage (inside NVIDIA Isaac Sim 4.5+ Python environment on an RTX GPU workstation):
  1. Generate expanded URDF first:
     xacro ros2_ws/src/lunqu_description/urdf/lunqu_rover.urdf.xacro \
       use_sim:=false enable_arm:=true > /tmp/lunqu_rover.urdf
  2. Run with Isaac Sim's python.sh:
     ~/.local/share/ov/pkg/isaac-sim-4.5.0/python.sh isaac_sim/convert_urdf_to_usd.py \
       --urdf /tmp/lunqu_rover.urdf --out isaac_sim/assets/lunqu_rover.usd
"""

from __future__ import annotations

import argparse
from pathlib import Path


def main() -> None:
    parser = argparse.ArgumentParser(description="Convert Lunqu URDF to Isaac Sim USD")
    parser.add_argument("--urdf", required=True, help="Expanded URDF file path")
    parser.add_argument("--out", default="isaac_sim/assets/lunqu_rover.usd", help="Output USD path")
    parser.add_argument("--headless", action="store_true", default=True)
    args = parser.parse_args()

    try:
        from isaacsim import SimulationApp
    except ImportError as exc:
        raise SystemExit(
            "This script must be executed with NVIDIA Isaac Sim's bundled python.sh "
            "on an RTX GPU workstation (Isaac Sim >= 4.2 / 4.5)."
        ) from exc

    sim_app = SimulationApp({"headless": args.headless})
    import omni.kit.commands
    from isaacsim.asset.importer.urdf import _urdf

    urdf_interface = _urdf.acquire_urdf_interface()
    import_config = _urdf.ImportConfig()
    import_config.merge_fixed_joints = False
    import_config.fix_base = False
    import_config.make_default_prim = True
    import_config.create_physics_scene = True
    import_config.default_drive_type = _urdf.UrdfJointTargetType.JOINT_DRIVE_VELOCITY
    import_config.default_drive_strength = 120.0
    import_config.default_position_drive_damping = 12.0

    out_path = Path(args.out).resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)

    omni.kit.commands.execute(
        "URDFParseAndImportFile",
        urdf_path=str(Path(args.urdf).resolve()),
        import_config=import_config,
        dest_path=str(out_path),
    )
    print(f"[Isaac Sim] Exported Lunqu rover USD -> {out_path}")
    sim_app.close()


if __name__ == "__main__":
    main()
