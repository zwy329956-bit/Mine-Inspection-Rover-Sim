#!/usr/bin/env python3
"""ROS 2 Node wrapping MineDisasterAgentOrchestrator.

Subscribes:
  - /lunqu/hazards/telemetry (std_msgs/String JSON)
Publishes:
  - /lunqu/agent/decision (std_msgs/String JSON)
  - /lunqu/agent/keepout_zones (std_msgs/String JSON -> Nav2 semantic costmap)
  - /lunqu/vla/task_goal (std_msgs/String natural-language goal for VLA layer)
"""

from __future__ import annotations

import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from lunqu_agent.orchestrator import MineDisasterAgentOrchestrator


class DisasterAgentNode(Node):
    def __init__(self) -> None:
        super().__init__("lunqu_disaster_agent")
        self.orchestrator = MineDisasterAgentOrchestrator()
        self._last_action = "CONTINUE"

        self.create_subscription(String, "/lunqu/hazards/telemetry", self._on_telemetry, 10)
        self.pub_decision = self.create_publisher(String, "/lunqu/agent/decision", 10)
        self.pub_keepout = self.create_publisher(String, "/lunqu/agent/keepout_zones", 10)
        self.pub_vla_goal = self.create_publisher(String, "/lunqu/vla/task_goal", 10)
        self.get_logger().info("Lunqu Multi-Hazard Agent Skill Orchestrator started.")

    def _on_telemetry(self, msg: String) -> None:
        try:
            telemetry = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        decision = self.orchestrator.step(telemetry)

        out_dec = String()
        out_dec.data = json.dumps(decision.to_dict(), ensure_ascii=False)
        self.pub_decision.publish(out_dec)

        out_ko = String()
        out_ko.data = json.dumps(decision.keepout_zones, ensure_ascii=False)
        self.pub_keepout.publish(out_ko)

        if decision.vla_task_instruction:
            out_vla = String()
            out_vla.data = decision.vla_task_instruction
            self.pub_vla_goal.publish(out_vla)

        if decision.action != self._last_action:
            self.get_logger().warn(
                f"[AGENT DECISION] {self._last_action} -> {decision.action} "
                f"(level={decision.overall_level}, risk={decision.overall_risk_score:.2f}, "
                f"skills={decision.invoked_skills})"
            )
            self._last_action = decision.action


def main() -> None:
    rclpy.init()
    node = DisasterAgentNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
