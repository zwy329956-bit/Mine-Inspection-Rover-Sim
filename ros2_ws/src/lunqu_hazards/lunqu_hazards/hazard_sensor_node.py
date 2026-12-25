#!/usr/bin/env python3
"""Multi-Source Mine Hazard Virtual Sensor Node & Nav2 Semantic Costmap Injector.

Reads the scenario ground-truth manifest (*_hazards_gt.json) and robot pose,
synthesizes physically grounded readings for the 4 target mine disasters:
  1. Roof Delamination (顶板离层)
  2. Water / Oil Inrush & Puddle Slip (涌水 / 油水)
  3. Microseismic Events (微震)
  4. Roof & Sidewall Cracks (裂缝)

Publishes:
  - /lunqu/hazards/telemetry (std_msgs/String, JSON @ 5 Hz) -> consumed by lunqu_agent
  - /hazards/costmap_cloud (sensor_msgs/PointCloud2 @ 2 Hz) -> injected into Nav2 semantic layer
"""

from __future__ import annotations

import json
import math
import struct
import time
from pathlib import Path
from typing import Any, Dict, List, Tuple

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import String

from lunqu_hazards.slip_monitor import compute_slip


def sample_hazards_at_pose(
    manifest: Dict[str, Any],
    x: float,
    y: float,
    v_wheel: float = 0.0,
    w_wheel: float = 0.0,
    v_gt: float = 0.0,
    w_gt: float = 0.0,
    imu_acc_rms: float = 0.05,
) -> Dict[str, Any]:
    """Pure deterministic + spatial-attenuation sampler (also unit-testable offline)."""
    hazards = manifest.get("hazards", {})
    slip = compute_slip(v_wheel, w_wheel, v_gt, w_gt)

    # 1. Roof delamination
    delam_reading = {"detected": False, "separation_mm": 2.5, "rate_mm_per_hr": 0.05, "anchor_tension_kn": 85.0, "zone_id": None}
    for dz in hazards.get("roof_delamination_zones", []):
        dist = math.hypot(x - dz["x"], y - dz["y"])
        rad = max(0.3, float(dz.get("radius", 1.2)))
        if dist <= rad * 1.4:
            att = max(0.0, 1.0 - (dist / (rad * 1.4)) ** 2)
            sep = 2.5 + (float(dz["separation_mm"]) - 2.5) * att
            rate = 0.05 + (float(dz["rate_mm_per_hr"]) - 0.05) * att
            ten = 85.0 + (float(dz.get("anchor_tension_kn", 120.0)) - 85.0) * att
            if sep > delam_reading["separation_mm"]:
                delam_reading = {
                    "detected": att > 0.25,
                    "zone_id": dz["id"],
                    "distance_m": round(dist, 3),
                    "separation_mm": round(sep, 2),
                    "rate_mm_per_hr": round(rate, 2),
                    "anchor_tension_kn": round(ten, 1),
                }

    # 2. Water / Oil inrush & puddles
    water_reading = {
        "detected": False,
        "zone_id": None,
        "fluid_type": "none",
        "inflow_lpm": 0.0,
        "conductivity_us_cm": 120.0,
        "specular_index": 0.08,
        "surface_mu": 0.88,
        "longitudinal_slip": slip.longitudinal_slip,
        "yaw_slip_rad_s": slip.yaw_slip_rad_s,
        "traction_state": slip.traction_state,
    }
    for wz in hazards.get("oil_water_zones", []):
        dist = math.hypot(x - wz["x"], y - wz["y"])
        rad = max(0.5, float(wz.get("radius", 0.9)))
        if dist <= rad + 0.8:
            att = max(0.0, 1.0 - max(0.0, dist - rad * 0.6) / (rad + 0.8))
            inflow = float(wz.get("inflow_lpm", 5.0)) * att
            if inflow >= water_reading["inflow_lpm"]:
                water_reading.update({
                    "detected": dist <= rad + 0.5,
                    "zone_id": wz["id"],
                    "distance_m": round(dist, 3),
                    "fluid_type": wz.get("fluid_type", "water"),
                    "inflow_lpm": round(inflow, 2),
                    "conductivity_us_cm": round(120.0 + (float(wz.get("conductivity_us_cm", 1400.0)) - 120.0) * att, 1),
                    "specular_index": round(0.08 + (float(wz.get("specular_index", 0.75)) - 0.08) * att, 3),
                    "surface_mu": float(wz.get("mu", 0.20)) if dist <= rad else 0.88,
                })

    # 3. Microseismic events
    seismic_reading = {
        "detected": False,
        "zone_id": None,
        "energy_j": 12.0,
        "peak_freq_hz": 85.0,
        "event_rate_per_min": 0.2,
        "b_value": 1.15,
        "imu_acc_rms": round(imu_acc_rms, 4),
    }
    for sz in hazards.get("microseismic_zones", []):
        dist = math.hypot(x - sz["x"], y - sz["y"])
        rad = max(0.8, float(sz.get("radius", 2.0)))
        if dist <= rad * 1.5:
            att = max(0.0, 1.0 - (dist / (rad * 1.5)) ** 1.5)
            energy = 12.0 + (float(sz["energy_j"]) - 12.0) * att
            if energy > seismic_reading["energy_j"]:
                seismic_reading = {
                    "detected": att > 0.20,
                    "zone_id": sz["id"],
                    "distance_m": round(dist, 3),
                    "energy_j": round(energy, 1),
                    "peak_freq_hz": round(85.0 + (float(sz["peak_freq_hz"]) - 85.0) * att, 1),
                    "event_rate_per_min": round(0.2 + (float(sz["event_rate_per_min"]) - 0.2) * att, 2),
                    "b_value": round(1.15 + (float(sz["b_value"]) - 1.15) * att, 3),
                    "imu_acc_rms": round(imu_acc_rms + 0.45 * att, 4),
                }

    # 4. Roof & sidewall cracks (visible within camera footprint)
    crack_reading = {
        "detected": False,
        "zone_id": None,
        "surface": "none",
        "width_mm": 0.0,
        "length_m": 0.0,
        "growth_mm_per_day": 0.0,
        "confidence": 0.0,
    }
    for ck in hazards.get("cracks", []):
        dist = math.hypot(x - ck["x"], y - ck["y"])
        rad = max(0.5, float(ck.get("radius", 0.9)))
        if dist <= rad:
            if float(ck["width_mm"]) > crack_reading["width_mm"]:
                crack_reading = {
                    "detected": True,
                    "zone_id": ck["id"],
                    "distance_m": round(dist, 3),
                    "surface": ck.get("surface", "roof"),
                    "width_mm": float(ck["width_mm"]),
                    "length_m": float(ck.get("length_m", 0.4)),
                    "growth_mm_per_day": float(ck.get("growth_mm_per_day", 0.5)),
                    "confidence": round(max(0.65, 0.96 - 0.25 * (dist / rad)), 3),
                }

    return {
        "timestamp": round(time.time(), 3),
        "scenario": manifest.get("scenario", "unknown"),
        "pose": {"x": round(x, 3), "y": round(y, 3)},
        "roof_delamination": delam_reading,
        "water_oil_inrush": water_reading,
        "microseismic": seismic_reading,
        "crack": crack_reading,
    }


def build_pointcloud2(points_xyz: List[Tuple[float, float, float]], frame_id: str, stamp) -> PointCloud2:
    msg = PointCloud2()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    msg.height = 1
    msg.width = len(points_xyz)
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = msg.point_step * msg.width
    msg.is_dense = True
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    buf = bytearray()
    for px, py, pz in points_xyz:
        buf.extend(struct.pack("<fff", px, py, pz))
    msg.data = bytes(buf)
    return msg


class HazardSensorNode(Node):
    def __init__(self) -> None:
        super().__init__("lunqu_hazard_sensor")
        self.declare_parameter("hazards_gt_path", "")
        self.declare_parameter("inject_oil_water_costmap", True)

        gt_path_str = self.get_parameter("hazards_gt_path").get_parameter_value().string_value
        self.inject_costmap = self.get_parameter("inject_oil_water_costmap").get_parameter_value().bool_value

        self.manifest: Dict[str, Any] = {"scenario": "empty", "hazards": {}}
        if gt_path_str and Path(gt_path_str).exists():
            self.manifest = json.loads(Path(gt_path_str).read_text(encoding="utf-8"))
            self.get_logger().info(f"Loaded hazards GT manifest: {gt_path_str}")
        else:
            self.get_logger().warn(f"Hazards GT manifest not found: '{gt_path_str}', running with empty hazards.")

        self.gt_x = 0.0
        self.gt_y = 0.0
        self.v_gt = 0.0
        self.w_gt = 0.0
        self.v_wheel = 0.0
        self.w_wheel = 0.0
        self.imu_rms = 0.04
        self.blocked_zones: List[Dict[str, float]] = []

        self.create_subscription(Odometry, "/ground_truth/odom", self._on_gt_odom, 20)
        self.create_subscription(Odometry, "/wheel/odom", self._on_wheel_odom, 20)
        self.create_subscription(Imu, "/imu/data", self._on_imu, 50)
        self.create_subscription(String, "/lunqu/agent/keepout_zones", self._on_keepout, 10)

        self.pub_telemetry = self.create_publisher(String, "/lunqu/hazards/telemetry", 10)
        self.pub_cloud = self.create_publisher(PointCloud2, "/hazards/costmap_cloud", 10)

        self.create_timer(0.2, self._publish_telemetry)   # 5 Hz
        self.create_timer(0.5, self._publish_costmap_cloud)  # 2 Hz

    def _on_gt_odom(self, msg: Odometry) -> None:
        self.gt_x = msg.pose.pose.position.x
        self.gt_y = msg.pose.pose.position.y
        self.v_gt = msg.twist.twist.linear.x
        self.w_gt = msg.twist.twist.angular.z

    def _on_wheel_odom(self, msg: Odometry) -> None:
        self.v_wheel = msg.twist.twist.linear.x
        self.w_wheel = msg.twist.twist.angular.z

    def _on_imu(self, msg: Imu) -> None:
        ax = msg.linear_acceleration.x
        ay = msg.linear_acceleration.y
        az = msg.linear_acceleration.z - 9.81
        mag = math.sqrt(ax * ax + ay * ay + az * az)
        self.imu_rms = 0.85 * self.imu_rms + 0.15 * mag

    def _on_keepout(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            if isinstance(data, list):
                self.blocked_zones = data
        except json.JSONDecodeError:
            pass

    def _publish_telemetry(self) -> None:
        packet = sample_hazards_at_pose(
            self.manifest,
            self.gt_x,
            self.gt_y,
            self.v_wheel,
            self.w_wheel,
            self.v_gt,
            self.w_gt,
            self.imu_rms,
        )
        out = String()
        out.data = json.dumps(packet, ensure_ascii=False)
        self.pub_telemetry.publish(out)

    def _publish_costmap_cloud(self) -> None:
        """Publish semantic obstacle boundary rings for severe oil/water or agent-flagged keepout zones."""
        pts: List[Tuple[float, float, float]] = []
        if self.inject_costmap:
            for wz in self.manifest.get("hazards", {}).get("oil_water_zones", []):
                # Only mark detected low-friction oil patches within 2.8 m forward vision range
                if float(wz.get("mu", 0.3)) <= 0.15 and math.hypot(self.gt_x - wz["x"], self.gt_y - wz["y"]) < 3.0:
                    lx = float(wz.get("length", 1.0)) * 0.45
                    wy = float(wz.get("width", 0.8)) * 0.45
                    for dx in (-lx, 0.0, lx):
                        for dy in (-wy, 0.0, wy):
                            pts.append((float(wz["x"]) + dx, float(wz["y"]) + dy, 0.12))

        for kz in self.blocked_zones:
            cx, cy, rad = float(kz["x"]), float(kz["y"]), float(kz.get("radius", 0.6))
            for i in range(12):
                ang = 2.0 * math.pi * i / 12.0
                pts.append((cx + rad * math.cos(ang), cy + rad * math.sin(ang), 0.15))

        cloud = build_pointcloud2(pts, "map", self.get_clock().now().to_msg())
        self.pub_cloud.publish(cloud)


def main() -> None:
    rclpy.init()
    node = HazardSensorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
