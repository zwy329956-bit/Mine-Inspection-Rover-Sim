#!/usr/bin/env python3
"""Hardware-Compatible HTTP Bridge (:8002) for Lunqu Mine Inspection Rover.

Mirrors the exact HTTP/1.1 API of real hardware sensor_reader.py (:8002/data, /cmd)
from zwy329956-bit/xunjianending so existing wheel_odom.py, calib_server.py, and
Pi 5 web dashboards can run against the Gazebo / Isaac Sim rover seamlessly.
"""

from __future__ import annotations

import json
import math
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

COUNTS_PER_M = 8860.0
W_EFF = 0.245


class RoverHttpBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("lunqu_http_bridge")
        self.declare_parameter("http_port", 8002)
        self.http_port = self.get_parameter("http_port").get_parameter_value().integer_value

        self.lock = threading.Lock()
        self.state = {
            "ok": True,
            "th": 24.5,
            "lig": 22,
            "mq2": 210,
            "mqr": 100,
            "dist_mm": 1500,
            "vl": 0,
            "vr": 0,
            "age_ms": 0,
            "port": "sim://gazebo_harmonic",
            "ts": time.time(),
            "hazards": {},
        }
        self._last_odom_t = time.time()

        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/wheel/odom", self._on_odom, 20)
        self.create_subscription(LaserScan, "/sonar/scan", self._on_sonar, 10)
        self.create_subscription(String, "/lunqu/hazards/telemetry", self._on_hazards, 10)

        self._start_http_server()

    def _on_odom(self, msg: Odometry) -> None:
        vx = msg.twist.twist.linear.x
        wz = msg.twist.twist.angular.z
        # Inverse differential kinematics -> real STM32 counts/s unit
        v_l = vx - 0.5 * wz * W_EFF
        v_r = vx + 0.5 * wz * W_EFF
        now = time.time()
        with self.lock:
            self.state["vl"] = int(round(v_l * COUNTS_PER_M))
            self.state["vr"] = int(round(v_r * COUNTS_PER_M))
            self.state["ts"] = round(now, 3)
            self._last_odom_t = now

    def _on_sonar(self, msg: LaserScan) -> None:
        valid = [r for r in msg.ranges if math.isfinite(r) and r >= msg.range_min]
        dist_mm = int(round(min(valid) * 1000.0)) if valid else 4000
        with self.lock:
            self.state["dist_mm"] = dist_mm

    def _on_hazards(self, msg: String) -> None:
        try:
            hz = json.loads(msg.data)
            with self.lock:
                self.state["hazards"] = hz
                # Modulate synthetic environmental sensors mildly from mine hazards
                if hz.get("water_oil_inrush", {}).get("detected"):
                    self.state["th"] = 21.8
                else:
                    self.state["th"] = 24.5
        except json.JSONDecodeError:
            pass

    def send_wheel_counts(self, l_cps: float, r_cps: float) -> None:
        l_cps = max(-4300.0, min(4300.0, l_cps))
        r_cps = max(-4300.0, min(4300.0, r_cps))
        vl_mps = l_cps / COUNTS_PER_M
        vr_mps = r_cps / COUNTS_PER_M
        tw = Twist()
        tw.linear.x = 0.5 * (vl_mps + vr_mps)
        tw.angular.z = (vr_mps - vl_mps) / W_EFF
        self.pub_cmd.publish(tw)

    def snapshot(self) -> dict:
        with self.lock:
            snap = dict(self.state)
            snap["age_ms"] = int((time.time() - self._last_odom_t) * 1000.0)
            return snap

    def _start_http_server(self) -> None:
        bridge = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, fmt, *args):
                pass

            def _send_json(self, payload: dict, status: int = 200) -> None:
                raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
                self.send_response(status)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(raw)))
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                self.wfile.write(raw)

            def do_GET(self):
                parsed = urllib.parse.urlparse(self.path)
                if parsed.path == "/data":
                    self._send_json(bridge.snapshot())
                elif parsed.path == "/cmd":
                    qs = urllib.parse.parse_qs(parsed.query)
                    l_val = float(qs.get("l", ["0"])[0])
                    r_val = float(qs.get("r", ["0"])[0])
                    bridge.send_wheel_counts(l_val, r_val)
                    self._send_json({"ok": True, "l": l_val, "r": r_val})
                elif parsed.path == "/health":
                    self._send_json({"ok": True, "counts_per_m": COUNTS_PER_M, "wheel_base": W_EFF})
                else:
                    self._send_json({"error": "not found"}, 404)

        server = ThreadingHTTPServer(("0.0.0.0", self.http_port), Handler)
        server.daemon_threads = True
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.get_logger().info(f"Lunqu hardware-compatible HTTP bridge listening on :{self.http_port}")


def main() -> None:
    rclpy.init()
    node = RoverHttpBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
