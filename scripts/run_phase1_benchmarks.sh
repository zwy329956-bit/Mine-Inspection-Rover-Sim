#!/usr/bin/env bash
# Phase 1 Quantitative Real-Simulation Benchmarks in Gazebo Harmonic
# Produces 3 real simulation JSONL logs inside /host_out (default /workspace/evaluation/results):
#   1. run_fusion_avoid.jsonl    : Autonomous patrol (fusion SLAM + EKF + safety + oil avoidance)
#   2. run_pure_oil_stress.jsonl : Autonomous patrol (pure_lidar + safety + crossing oil/water zones)
#   3. run_estop_verify.jsonl    : Independent safety supervisor HARD_ESTOP test with Agent DISABLED
set -eo pipefail

source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1

OUT_DIR="${1:-/workspace/evaluation/results}"
mkdir -p "${OUT_DIR}"

kill_sim() {
  pkill -TERM -f "ros2 launch" 2>/dev/null || true
  pkill -TERM -f "gz sim" 2>/dev/null || true
  pkill -TERM -f "cartographer_node" 2>/dev/null || true
  pkill -TERM -f "ekf_node" 2>/dev/null || true
  pkill -TERM -f "patrol_mission_node" 2>/dev/null || true
  pkill -TERM -f "safety_supervisor_node" 2>/dev/null || true
  pkill -TERM -f "hazard_sensor_node" 2>/dev/null || true
  pkill -TERM -f "agent_ros_node" 2>/dev/null || true
  sleep 2
}

run_patrol_case() {
  local CASE_NAME="$1"
  local SLAM_MODE="$2"
  local AVOID_OIL="$3"
  local DURATION_S="$4"
  local LOG_FILE="${OUT_DIR}/${CASE_NAME}.jsonl"

  echo "=================================================================="
  echo ">>> Running Gazebo Benchmark: ${CASE_NAME} (slam=${SLAM_MODE}, avoid_oil=${AVOID_OIL}, T=${DURATION_S}s)"
  echo "=================================================================="
  rm -f "${LOG_FILE}"

  ros2 launch lunqu_slam_nav full_mine_sim.launch.py \
    scenario:=complex_oil_rock \
    headless:=true \
    slam_mode:="${SLAM_MODE}" \
    enable_nav2:=false \
    enable_agent:=true \
    enable_http_bridge:=false \
    enable_safety:=true \
    enable_patrol:=true \
    avoid_oil_water:="${AVOID_OIL}" \
    patrol_log:="${LOG_FILE}" \
    max_patrol_s:="${DURATION_S}" > "${OUT_DIR}/${CASE_NAME}.launch.log" 2>&1 &

  # Wait until patrol duration completes (+12s startup buffer) or patrol marks done
  local MAX_WAIT=$((DURATION_S + 16))
  for i in $(seq 1 "${MAX_WAIT}"); do
    if [ -f "${LOG_FILE}" ] && tail -n 1 "${LOG_FILE}" 2>/dev/null | grep -q '"done": true'; then
      echo ">>> ${CASE_NAME} finished early at t=${i}s"
      break
    fi
    sleep 1
  done

  kill_sim
  echo ">>> ${CASE_NAME}: recorded $(wc -l < "${LOG_FILE}" 2>/dev/null || echo 0) samples -> ${LOG_FILE}"
}

run_estop_case() {
  local LOG_FILE="${OUT_DIR}/run_estop_verify.jsonl"
  echo "=================================================================="
  echo ">>> Running Independent Safety Supervisor HARD_ESTOP Test (Agent DISABLED)"
  echo "=================================================================="
  rm -f "${LOG_FILE}"

  # Spawn directly facing boulder_1 (at x=4.9, y=-0.45) from x=3.85, y=-0.45
  ros2 launch lunqu_slam_nav sim_world.launch.py \
    scenario:=complex_oil_rock \
    headless:=true \
    enable_cameras:=false \
    spawn_x:=3.85 \
    spawn_y:=-0.45 \
    spawn_z:=0.05 > "${OUT_DIR}/run_estop_sim.log" 2>&1 &

  ros2 run lunqu_patrol safety_supervisor_node --ros-args -p use_sim_time:=true -p stop_dist_m:=0.30 > "${OUT_DIR}/run_estop_safety.log" 2>&1 &

  sleep 7

  # Record safety state + ground truth while driving straight at boulder_1
  python3 - "${LOG_FILE}" <<'PYEOF' &
import json, sys, time
import rclpy
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from geometry_msgs.msg import Twist

out_path = sys.argv[1]
rclpy.init()
node = rclpy.create_node("estop_probe")
pub = node.create_publisher(Twist, "/cmd_vel_nav", 20)
state = {"gt_x": 3.85, "gt_y": -0.45, "v_gt": 0.0, "safety": {}}

def on_gt(msg):
    state["gt_x"] = round(msg.pose.pose.position.x, 4)
    state["gt_y"] = round(msg.pose.pose.position.y, 4)
    state["v_gt"] = round(msg.twist.twist.linear.x, 4)

def on_safe(msg):
    try:
        state["safety"] = json.loads(msg.data)
    except Exception:
        pass

node.create_subscription(Odometry, "/ground_truth/odom", on_gt, 20)
node.create_subscription(String, "/lunqu/safety/state", on_safe, 20)

t0 = time.monotonic()
with open(out_path, "w", encoding="utf-8") as fp:
    while time.monotonic() - t0 < 9.0:
        tw = Twist()
        tw.linear.x = 0.32
        pub.publish(tw)
        rclpy.spin_once(node, timeout_sec=0.05)
        row = {"t": round(time.monotonic() - t0, 3), **state}
        fp.write(json.dumps(row) + "\n")
        fp.flush()
        time.sleep(0.05)

node.destroy_node()
rclpy.shutdown()
PYEOF
  local PROBE_PID=$!
  wait "${PROBE_PID}" || true
  kill_sim
  echo ">>> run_estop_verify: recorded $(wc -l < "${LOG_FILE}" 2>/dev/null || echo 0) samples -> ${LOG_FILE}"
}

run_patrol_case "run_fusion_avoid" "fusion" "true" 70
run_patrol_case "run_pure_oil_stress" "pure_lidar" "false" 70
run_estop_case

echo "=== ALL PHASE 1 BENCHMARKS COMPLETE ==="
