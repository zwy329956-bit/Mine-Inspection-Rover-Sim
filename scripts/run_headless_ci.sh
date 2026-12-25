#!/usr/bin/env bash
# End-to-end Headless Verification Script (runs inside lunqu-mine-sim:jazzy Docker container)
set -eo pipefail

source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash

echo "=== 1. Running Python Smoke Tests (World Gen, Slip, Multi-Hazard Agent, VLA, Eval) ==="
python3 /workspace/evaluation/run_smoke_tests.py

echo "=== 2. Verifying Xacro Expansion (Standard & Arm-Equipped) ==="
XACRO_PATH="$(ros2 pkg prefix lunqu_description)/share/lunqu_description/urdf/lunqu_rover.urdf.xacro"
xacro "${XACRO_PATH}" use_sim:=true enable_arm:=false > /tmp/lunqu_base.urdf
xacro "${XACRO_PATH}" use_sim:=true enable_arm:=true  > /tmp/lunqu_arm.urdf
grep -q "laser_joint" /tmp/lunqu_base.urdf
grep -q "arm_joint_1_yaw" /tmp/lunqu_arm.urdf
echo "[PASS] Xacro URDF expanded cleanly (base=$(wc -l < /tmp/lunqu_base.urdf) lines, arm=$(wc -l < /tmp/lunqu_arm.urdf) lines)"

echo "=== 3. Launching Headless Gazebo Harmonic + Bridge + EKF + Hazards + Agent + HTTP :8002 ==="
export LIBGL_ALWAYS_SOFTWARE=1
ros2 launch lunqu_slam_nav full_mine_sim.launch.py \
  scenario:=complex_oil_rock \
  headless:=true \
  enable_nav2:=false \
  enable_agent:=true \
  enable_http_bridge:=true > /tmp/sim_launch.log 2>&1 &
SIM_PID=$!

cleanup() {
  kill -TERM "${SIM_PID}" 2>/dev/null || true
  sleep 1
  pkill -f "gz sim" 2>/dev/null || true
}
trap cleanup EXIT

# Wait for Gazebo clock & rover odom to come alive
echo "Waiting for Gazebo Harmonic physics & ROS 2 bridge..."
for i in $(seq 1 25); do
  if ros2 topic list 2>/dev/null | grep -q "/wheel/odom"; then
    break
  fi
  sleep 1
done

# Drive rover forward for 4 seconds to verify physics motion & telemetry
ros2 topic pub -r 5 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.25}, angular: {z: 0.0}}" >/dev/null 2>&1 &
PUB_PID=$!
sleep 6
kill "${PUB_PID}" 2>/dev/null || true

echo "=== 4. Checking Live ROS 2 Topics (GT, Odom, LiDAR /scan, Cartographer /map, Hazards, Agent) & :8002 Bridge ==="
timeout 8 ros2 topic echo --once --no-arr /ground_truth/odom
timeout 8 ros2 topic echo --once --no-arr /wheel/odom
timeout 10 ros2 topic echo --once --no-arr /scan
timeout 12 ros2 topic echo --once --no-arr /map
timeout 8 ros2 topic echo --once /lunqu/hazards/telemetry
timeout 8 ros2 topic echo --once /lunqu/agent/decision

echo "=== Checking :8002/data Hardware-Compatible HTTP Endpoint ==="
curl -sS --max-time 5 http://127.0.0.1:8002/data
echo ""
echo "[PASS] Full headless Gazebo + ROS 2 + SLAM + Multi-Hazard Agent + :8002 HTTP verification succeeded!"
