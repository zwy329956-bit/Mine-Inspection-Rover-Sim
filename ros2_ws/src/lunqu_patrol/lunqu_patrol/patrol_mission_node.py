#!/usr/bin/env python3
"""Autonomous Coal-Mine Roadway Patrol & Reactive Avoidance Mission Node.

Autonomously navigates scenario inspection waypoints through complex coal-mine
roadways (L-bends, staggered rockfall boulders, gravel clusters, oil/water
low-friction patches) while:
  1. Using EKF-fused odometry (/odometry/filtered) + 2D LiDAR (/scan) for
     smooth rockfall & wall-clearance steering (VFH/sector-gap reactive avoidance)
  2. Respecting oil/water semantic avoidance when enabled
  3. Routing all velocity commands through /cmd_vel_nav -> safety_supervisor_node
  4. Responding to Agent EMERGENCY_RETREAT (optional) by pausing/retreating
  5. Logging 10 Hz synchronized ground-truth, wheel, EKF, Cartographer TF,
     slip ratio, safety interlock, and Agent decision telemetry to JSONL!
"""

from __future__ import annotations

import json
import math
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


def _quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _wrap_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class PatrolMissionNode(Node):
    def __init__(self) -> None:
        super().__init__("lunqu_patrol_mission")
        self.declare_parameter("hazards_gt_path", "")
        self.declare_parameter("log_path", "/tmp/patrol_eval.jsonl")
        self.declare_parameter("cruise_speed", 0.24)
        self.declare_parameter("waypoint_tol_m", 0.32)
        self.declare_parameter("avoid_oil_water", True)
        self.declare_parameter("obey_agent_retreat", False)
        self.declare_parameter("use_ekf_pose", True)
        self.declare_parameter("max_duration_s", 110.0)

        gt_path = Path(self.get_parameter("hazards_gt_path").get_parameter_value().string_value)
        self.log_path = Path(self.get_parameter("log_path").get_parameter_value().string_value)
        self.cruise_speed = self.get_parameter("cruise_speed").get_parameter_value().double_value
        self.wp_tol = self.get_parameter("waypoint_tol_m").get_parameter_value().double_value
        self.avoid_oil = self.get_parameter("avoid_oil_water").get_parameter_value().bool_value
        self.obey_retreat = self.get_parameter("obey_agent_retreat").get_parameter_value().bool_value
        self.use_ekf_pose = self.get_parameter("use_ekf_pose").get_parameter_value().bool_value
        self.max_duration_s = self.get_parameter("max_duration_s").get_parameter_value().double_value

        self.manifest = json.loads(gt_path.read_text(encoding="utf-8")) if gt_path.exists() else {}
        raw_wps = self.manifest.get("waypoints", [])
        # Skip index 0 if it's the spawn start pose
        self.waypoints: List[Dict[str, Any]] = raw_wps[1:] if len(raw_wps) > 1 else raw_wps
        self.oil_zones = self.manifest.get("hazards", {}).get("oil_water_zones", [])
        self.spawn_x = float(self.manifest.get("spawn_pose", {}).get("x", 0.8))
        self.spawn_y = float(self.manifest.get("spawn_pose", {}).get("y", 0.0))

        self.wp_idx = 0
        self.mission_done = False
        self.retreating = False
        self.start_wall = time.monotonic()

        # Sensor states
        self.gt_pose = (self.spawn_x, self.spawn_y, 0.0)
        self.gt_twist = (0.0, 0.0)
        self.wheel_pose = (0.0, 0.0, 0.0)
        self.wheel_twist = (0.0, 0.0)
        self.ekf_pose = (0.0, 0.0, 0.0)
        self.ekf_ready = False
        self.gt_ready = False
        self.w_imu = 0.0
        self.scan_msg: Optional[LaserScan] = None
        self.safety_state = "INIT"
        self.front_min_m = 9.9
        self.agent_action = "CONTINUE"
        self.agent_skills: List[str] = []

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        self._log_fp = open(self.log_path, "w", encoding="utf-8")

        self.create_subscription(Odometry, "/ground_truth/odom", self._on_gt, 20)
        self.create_subscription(Odometry, "/wheel/odom", self._on_wheel, 20)
        self.create_subscription(Odometry, "/odometry/filtered", self._on_ekf, 20)
        self.create_subscription(Imu, "/imu/data", self._on_imu, 50)
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_subscription(String, "/lunqu/safety/state", self._on_safety, 10)
        self.create_subscription(String, "/lunqu/agent/decision", self._on_agent, 10)

        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel_nav", 20)
        self.pub_status = self.create_publisher(String, "/lunqu/patrol/status", 10)

        self.create_timer(0.1, self._step)  # 10 Hz control & evaluation log
        self.get_logger().info(
            f"Patrol Mission initialized: scenario={self.manifest.get('scenario')}, "
            f"{len(self.waypoints)} waypoints, avoid_oil={self.avoid_oil}, log={self.log_path}"
        )

    def _on_gt(self, msg: Odometry) -> None:
        self.gt_pose = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            _quat_to_yaw(msg.pose.pose.orientation),
        )
        self.gt_twist = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        self.gt_ready = True

    def _on_wheel(self, msg: Odometry) -> None:
        self.wheel_pose = (
            msg.pose.pose.position.x + self.spawn_x,
            msg.pose.pose.position.y + self.spawn_y,
            _quat_to_yaw(msg.pose.pose.orientation),
        )
        self.wheel_twist = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def _on_ekf(self, msg: Odometry) -> None:
        self.ekf_pose = (
            msg.pose.pose.position.x + self.spawn_x,
            msg.pose.pose.position.y + self.spawn_y,
            _quat_to_yaw(msg.pose.pose.orientation),
        )
        self.ekf_ready = True

    def _on_imu(self, msg: Imu) -> None:
        self.w_imu = msg.angular_velocity.z

    def _on_scan(self, msg: LaserScan) -> None:
        self.scan_msg = msg

    def _on_safety(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            self.safety_state = d.get("state", "UNKNOWN")
            self.front_min_m = float(d.get("front_min_m", 9.9))
        except json.JSONDecodeError:
            pass

    def _on_agent(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            self.agent_action = d.get("action", "CONTINUE")
            self.agent_skills = d.get("invoked_skills", [])
            if self.obey_retreat and self.agent_action == "EMERGENCY_RETREAT":
                self.retreating = True
        except json.JSONDecodeError:
            pass

    def _lookup_slam_xy(self) -> Optional[Tuple[float, float]]:
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            return (
                round(tf.transform.translation.x + self.spawn_x, 4),
                round(tf.transform.translation.y + self.spawn_y, 4),
            )
        except Exception:
            return None

    def _lidar_avoidance_steering(self) -> Tuple[float, float, float]:
        """Compute reactive repulsion angular bias + front/left/right clearances from /scan."""
        if self.scan_msg is None:
            return 0.0, 9.9, 9.9
        msg = self.scan_msg
        front_min = 9.9
        left_min = 9.9
        right_min = 9.9
        repulse_wz = 0.0
        ang = msg.angle_min

        for r in msg.ranges:
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                if abs(ang) <= math.radians(28.0):
                    front_min = min(front_min, r)
                if math.radians(15.0) <= ang <= math.radians(85.0):
                    left_min = min(left_min, r)
                if math.radians(-85.0) <= ang <= math.radians(-15.0):
                    right_min = min(right_min, r)
                # Smooth repulsive torque from obstacles within 0.85 m in front hemisphere
                if abs(ang) <= math.radians(80.0) and r < 0.85:
                    strength = ((0.85 - r) / 0.85) ** 2
                    # Obstacle on left (ang > 0) pushes right (negative wz), and vice versa
                    sign = -1.0 if ang >= 0.0 else 1.0
                    # For dead-ahead obstacle (|ang| < 12 deg), bias toward whichever side has more room later
                    if abs(ang) >= math.radians(10.0):
                        repulse_wz += sign * strength * 0.032
            ang += msg.angle_increment

        # Break symmetry cleanly if blocked dead-ahead
        if front_min < 0.85:
            open_bias = 0.95 if left_min >= right_min else -0.95
            repulse_wz += open_bias * ((0.85 - front_min) / 0.85)

        return max(-1.05, min(1.05, repulse_wz)), front_min, min(left_min, right_min)

    def _oil_repulsion_wz(self, rx: float, ry: float, ryaw: float) -> float:
        """Semantic repulsion around severe oil patches (mu <= 0.18) steering onto dry lane."""
        if not self.avoid_oil:
            return 0.0
        wz_bias = 0.0
        for wz in self.oil_zones:
            if float(wz.get("mu", 0.3)) > 0.18:
                continue
            dx = float(wz["x"]) - rx
            dy = float(wz["y"]) - ry
            dist = math.hypot(dx, dy)
            rad = float(wz.get("radius", 0.8)) + 0.65
            if 0.05 < dist < rad + 0.8:
                rel_ang = _wrap_angle(math.atan2(dy, dx) - ryaw)
                if abs(rel_ang) < math.radians(85.0):
                    wz_bias += (-0.90 if rel_ang >= 0.0 else 0.90) * max(0.0, 1.0 - dist / (rad + 0.8))
        return max(-0.85, min(0.85, wz_bias))

    def _in_oil_water_zone(self, x: float, y: float) -> Optional[str]:
        for wz in self.oil_zones:
            lx = float(wz.get("length", 1.0)) * 0.5
            wy = float(wz.get("width", 0.8)) * 0.5
            if abs(x - float(wz["x"])) <= lx and abs(y - float(wz["y"])) <= wy:
                return str(wz.get("id", "oil_water"))
        return None

    def _step(self) -> None:
        if not self.gt_ready:
            return

        elapsed = time.monotonic() - self.start_wall
        slam_xy = self._lookup_slam_xy()
        if slam_xy is not None and self.ekf_ready:
            rx, ry, ryaw = slam_xy[0], slam_xy[1], self.ekf_pose[2]
        elif self.use_ekf_pose and self.ekf_ready:
            rx, ry, ryaw = self.ekf_pose
        else:
            rx, ry, ryaw = self.wheel_pose

        tw = Twist()
        repulse_wz, front_min, side_min = self._lidar_avoidance_steering()

        if elapsed > self.max_duration_s:
            self.mission_done = True

        if self.mission_done:
            tw.linear.x = 0.0
            tw.angular.z = 0.0
        elif self.retreating:
            # Controlled reverse retreat away from critical coupled hazard
            tw.linear.x = -0.15
            tw.angular.z = 0.0
        elif self.wp_idx < len(self.waypoints):
            wp = self.waypoints[self.wp_idx]
            tx, ty = float(wp["x"]), float(wp["y"])
            dist_goal = math.hypot(tx - rx, ty - ry)
            if dist_goal <= self.wp_tol:
                self.get_logger().info(
                    f"[PATROL] Reached waypoint {self.wp_idx + 1}/{len(self.waypoints)}: "
                    f"{wp.get('name', self.wp_idx)} (gt=({self.gt_pose[0]:.2f}, {self.gt_pose[1]:.2f}))"
                )
                self.wp_idx += 1
                if self.wp_idx >= len(self.waypoints):
                    self.mission_done = True
                    self.get_logger().info("[PATROL] All mine roadway inspection waypoints completed!")
            else:
                heading_err = _wrap_angle(math.atan2(ty - ry, tx - rx) - ryaw)
                oil_wz = self._oil_repulsion_wz(rx, ry, ryaw)
                desired_wz = 1.35 * heading_err + repulse_wz + oil_wz
                desired_wz = max(-0.95, min(0.95, desired_wz))

                # Slow down for sharp turns or close boulders
                if abs(heading_err) > math.radians(55.0) or front_min < 0.42:
                    desired_vx = 0.05 if front_min > 0.32 else 0.0
                else:
                    turn_scale = max(0.35, 1.0 - abs(desired_wz) * 0.55)
                    obs_scale = min(1.0, max(0.30, (front_min - 0.28) / 0.55))
                    desired_vx = self.cruise_speed * turn_scale * obs_scale

                tw.linear.x = desired_vx
                tw.angular.z = desired_wz

        self.pub_cmd.publish(tw)

        # Compute real-time slip & log synchronized metrics
        v_w, w_w = self.wheel_twist
        v_g, w_g = self.gt_twist
        denom = max(abs(v_w), abs(v_g), 0.08)
        long_slip = 0.0 if (abs(v_w) < 0.03 and abs(v_g) < 0.03) else min(1.0, abs(v_w - v_g) / denom)
        slam_xy = self._lookup_slam_xy()
        oil_hit = self._in_oil_water_zone(self.gt_pose[0], self.gt_pose[1])

        row = {
            "t_elapsed": round(elapsed, 3),
            "gt_xy": [round(self.gt_pose[0], 4), round(self.gt_pose[1], 4)],
            "gt_yaw": round(self.gt_pose[2], 4),
            "wheel_xy": [round(self.wheel_pose[0], 4), round(self.wheel_pose[1], 4)],
            "wheel_yaw": round(self.wheel_pose[2], 4),
            "ekf_xy": [round(self.ekf_pose[0], 4), round(self.ekf_pose[1], 4)],
            "ekf_yaw": round(self.ekf_pose[2], 4),
            "slam_xy": list(slam_xy) if slam_xy else None,
            "v_wheel": round(v_w, 4),
            "v_gt": round(v_g, 4),
            "w_wheel": round(w_w, 4),
            "w_imu": round(self.w_imu, 4),
            "w_gt": round(w_g, 4),
            "longitudinal_slip": round(long_slip, 4),
            "yaw_slip_imu": round(abs(w_w - self.w_imu), 4),
            "front_min_m": round(front_min, 3),
            "side_min_m": round(side_min, 3),
            "safety_state": self.safety_state,
            "agent_action": self.agent_action,
            "agent_skills": self.agent_skills,
            "in_oil_water": oil_hit,
            "wp_idx": self.wp_idx,
            "done": self.mission_done,
        }
        self._log_fp.write(json.dumps(row, ensure_ascii=False) + "\n")
        self._log_fp.flush()

        st = String()
        st.data = json.dumps({
            "done": self.mission_done,
            "wp_idx": self.wp_idx,
            "total_wps": len(self.waypoints),
            "elapsed_s": round(elapsed, 1),
            "safety_state": self.safety_state,
            "agent_action": self.agent_action,
            "in_oil_water": oil_hit,
        })
        self.pub_status.publish(st)

    def destroy_node(self):
        self._log_fp.close()
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = PatrolMissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
