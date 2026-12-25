#!/usr/bin/env python3
"""Independent Low-Level Safety Supervisor Node.

Enforces the architectural boundary approved in design review:
  "Agent is responsible for multi-source risk assessment; the low-level
   safety layer independently owns emergency stop & slip speed clamping."

Hard local interlocks (20 Hz, zero dependency on LLM/Agent availability):
  1. 600 ms command watchdog (matches real STM32F103 s_rd_last timeout)
  2. Front obstacle hard E-stop (LiDAR front sector +-28 deg OR ultrasonic < stop_dist_m)
  3. Caution speed scaling between stop_dist_m and slow_dist_m
  4. Independent IMU-vs-Wheel yaw-slip guard (no ground-truth required!)
  5. Optional advisory speed cap from Agent (can only reduce speed, never bypass E-stop)
"""

from __future__ import annotations

import json
import math
import time
from typing import Tuple

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String


def arbitrate_safety_command(
    req_vx: float,
    req_wz: float,
    cmd_age_s: float,
    front_min_m: float,
    yaw_slip_rad_s: float,
    agent_speed_scale: float = 1.0,
    watchdog_s: float = 0.60,
    stop_dist_m: float = 0.28,
    slow_dist_m: float = 0.55,
) -> Tuple[float, float, str]:
    """Pure safety arbitration function (independently unit-testable)."""
    if cmd_age_s > watchdog_s:
        return 0.0, 0.0, "WATCHDOG_STOP"

    vx = max(-0.35, min(0.42, req_vx))
    wz = max(-1.20, min(1.20, req_wz))
    state = "OK"

    # 1. Hard local obstacle E-stop (blocks forward motion; permits turn-in-place or reverse escape)
    if front_min_m < stop_dist_m and vx > 0.0:
        vx = 0.0
        state = "HARD_ESTOP"
    elif front_min_m < slow_dist_m and vx > 0.0:
        ratio = max(0.15, (front_min_m - stop_dist_m) / max(0.05, slow_dist_m - stop_dist_m))
        vx *= ratio
        state = "CAUTION_SLOW"

    # 2. Independent IMU-vs-Wheel slip guard (protects against asymmetric oil/water traction loss)
    if yaw_slip_rad_s >= 0.28:
        vx *= 0.45
        wz *= 0.60
        if state == "OK":
            state = "SLIP_GUARD"
    elif yaw_slip_rad_s >= 0.14:
        vx *= 0.70
        if state == "OK":
            state = "SLIP_CAUTION"

    # 3. Advisory speed limit from Agent (only scales down, never bypasses HARD_ESTOP)
    cap = max(0.0, min(1.0, agent_speed_scale))
    if state != "HARD_ESTOP":
        vx *= cap
        if cap == 0.0 and req_vx > 0.0:
            state = "AGENT_HOLD"

    return round(vx, 4), round(wz, 4), state


class SafetySupervisorNode(Node):
    def __init__(self) -> None:
        super().__init__("lunqu_safety_supervisor")
        self.declare_parameter("stop_dist_m", 0.28)
        self.declare_parameter("slow_dist_m", 0.55)
        self.declare_parameter("watchdog_s", 0.60)
        self.declare_parameter("front_half_angle_deg", 28.0)

        self.stop_dist = self.get_parameter("stop_dist_m").get_parameter_value().double_value
        self.slow_dist = self.get_parameter("slow_dist_m").get_parameter_value().double_value
        self.watchdog_s = self.get_parameter("watchdog_s").get_parameter_value().double_value
        self.front_half_rad = math.radians(
            self.get_parameter("front_half_angle_deg").get_parameter_value().double_value
        )

        self.req_vx = 0.0
        self.req_wz = 0.0
        self.last_cmd_wall = 0.0
        self.lidar_front_min = 9.9
        self.sonar_min = 9.9
        self.w_wheel = 0.0
        self.w_imu = 0.0
        self.agent_scale = 1.0
        self.estop_count = 0
        self.last_state = "WATCHDOG_STOP"

        self.create_subscription(Twist, "/cmd_vel_nav", self._on_cmd_nav, 20)
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_subscription(LaserScan, "/sonar/scan", self._on_sonar, 10)
        self.create_subscription(Odometry, "/wheel/odom", self._on_wheel, 20)
        self.create_subscription(Imu, "/imu/data", self._on_imu, 50)
        self.create_subscription(String, "/lunqu/agent/decision", self._on_agent, 10)

        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 20)
        self.pub_state = self.create_publisher(String, "/lunqu/safety/state", 10)

        self.create_timer(0.05, self._tick)  # 20 Hz deterministic safety loop
        self.get_logger().info(
            f"Safety Supervisor active (stop<{self.stop_dist}m, slow<{self.slow_dist}m, watchdog={self.watchdog_s}s)"
        )

    def _on_cmd_nav(self, msg: Twist) -> None:
        self.req_vx = msg.linear.x
        self.req_wz = msg.angular.z
        self.last_cmd_wall = time.monotonic()

    def _on_scan(self, msg: LaserScan) -> None:
        dmin = 9.9
        ang = msg.angle_min
        for r in msg.ranges:
            if abs(ang) <= self.front_half_rad and math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                if r < dmin:
                    dmin = r
            ang += msg.angle_increment
        self.lidar_front_min = dmin

    def _on_sonar(self, msg: LaserScan) -> None:
        valid = [r for r in msg.ranges if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
        self.sonar_min = min(valid) if valid else 9.9

    def _on_wheel(self, msg: Odometry) -> None:
        self.w_wheel = msg.twist.twist.angular.z

    def _on_imu(self, msg: Imu) -> None:
        self.w_imu = msg.angular_velocity.z

    def _on_agent(self, msg: String) -> None:
        try:
            dec = json.loads(msg.data)
            # Only throttle speed if Agent asks for SLOW_INSPECT; allow reverse retreat even on EMERGENCY_RETREAT
            act = dec.get("action", "CONTINUE")
            if act == "EMERGENCY_RETREAT":
                self.agent_scale = 1.0  # patrol handles reverse retreat safely
            else:
                self.agent_scale = float(dec.get("speed_scale", 1.0))
        except (json.JSONDecodeError, ValueError):
            pass

    def _tick(self) -> None:
        now = time.monotonic()
        age = (now - self.last_cmd_wall) if self.last_cmd_wall > 0.0 else 999.0
        front_min = min(self.lidar_front_min, self.sonar_min)
        yaw_slip = abs(self.w_wheel - self.w_imu)

        vx, wz, state = arbitrate_safety_command(
            req_vx=self.req_vx,
            req_wz=self.req_wz,
            cmd_age_s=age,
            front_min_m=front_min,
            yaw_slip_rad_s=yaw_slip,
            agent_speed_scale=self.agent_scale,
            watchdog_s=self.watchdog_s,
            stop_dist_m=self.stop_dist,
            slow_dist_m=self.slow_dist,
        )

        if state == "HARD_ESTOP" and self.last_state != "HARD_ESTOP":
            self.estop_count += 1
            self.get_logger().warn(f"[SAFETY HARD_ESTOP] front obstacle at {front_min:.3f} m -> vx clamped to 0")
        self.last_state = state

        out = Twist()
        out.linear.x = vx
        out.angular.z = wz
        self.pub_cmd.publish(out)

        status = String()
        status.data = json.dumps({
            "state": state,
            "front_min_m": round(front_min, 3),
            "lidar_front_m": round(self.lidar_front_min, 3),
            "sonar_m": round(self.sonar_min, 3),
            "yaw_slip_imu_rad_s": round(yaw_slip, 4),
            "cmd_out": {"vx": vx, "wz": wz},
            "estop_count": self.estop_count,
        })
        self.pub_state.publish(status)


def main() -> None:
    rclpy.init()
    node = SafetySupervisorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
