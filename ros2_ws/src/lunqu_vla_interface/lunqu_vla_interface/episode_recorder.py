#!/usr/bin/env python3
"""Synchronized Sim Episode Recorder for Imitation Learning & VLA Fine-Tuning.

Records synchronized JSONL trajectories of pose, twist, wheel/arm joints,
hazard telemetry, Agent language goals, and commanded actions.
"""

from __future__ import annotations

import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String


class EpisodeRecorderNode(Node):
    def __init__(self) -> None:
        super().__init__("lunqu_episode_recorder")
        self.declare_parameter("output_path", "/tmp/lunqu_vla_episode.jsonl")
        self.out_path = Path(self.get_parameter("output_path").get_parameter_value().string_value)
        self.out_path.parent.mkdir(parents=True, exist_ok=True)
        self._fp = open(self.out_path, "w", encoding="utf-8")

        self.pose = [0.0, 0.0, 0.0]
        self.twist = [0.0, 0.0]
        self.cmd = [0.0, 0.0]
        self.arm_joints = [0.0, 0.0, 0.0, 0.0]
        self.goal = "常规巷道巡检"
        self.hazard = {}

        self.create_subscription(Odometry, "/ground_truth/odom", self._on_odom, 20)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 20)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 20)
        self.create_subscription(String, "/lunqu/vla/task_goal", self._on_goal, 10)
        self.create_subscription(String, "/lunqu/hazards/telemetry", self._on_hazard, 10)
        self.create_timer(0.1, self._record_step)  # 10 Hz
        self.get_logger().info(f"Recording VLA episode to {self.out_path}")

    def _on_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = [round(msg.pose.pose.position.x, 4), round(msg.pose.pose.position.y, 4), round(yaw, 4)]
        self.twist = [round(msg.twist.twist.linear.x, 4), round(msg.twist.twist.angular.z, 4)]

    def _on_cmd(self, msg: Twist) -> None:
        self.cmd = [round(msg.linear.x, 4), round(msg.angular.z, 4)]

    def _on_joints(self, msg: JointState) -> None:
        names = ["arm_joint_1_yaw", "arm_joint_2_shoulder", "arm_joint_3_elbow", "arm_joint_4_wrist"]
        name_map = dict(zip(msg.name, msg.position))
        self.arm_joints = [round(float(name_map.get(n, 0.0)), 4) for n in names]

    def _on_goal(self, msg: String) -> None:
        self.goal = msg.data

    def _on_hazard(self, msg: String) -> None:
        try:
            self.hazard = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _record_step(self) -> None:
        row = {
            "ts": round(time.time(), 3),
            "language_instruction": self.goal,
            "state": {
                "base_pose_xyyaw": self.pose,
                "base_twist_vw": self.twist,
                "arm_joints": self.arm_joints,
            },
            "action": {"cmd_vw": self.cmd},
            "hazard_pose": self.hazard.get("pose", {}),
        }
        self._fp.write(json.dumps(row, ensure_ascii=False) + "\n")
        self._fp.flush()

    def destroy_node(self):
        self._fp.close()
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = EpisodeRecorderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
