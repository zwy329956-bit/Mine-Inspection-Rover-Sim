# 3D 机器人实时可视化与参数转换调试指南（零造轮子 · 全现成成熟工具链）

本仿真平台本身即为完整 **3D 刚体物理 + 3D 渲染仿真**，无需自己重写 3D 前端。推荐直接使用 ROS 2 生态最成熟的 4 款现成工具观察机器人 3D 运行与各参数/坐标系的实时转换：

<p align="center">
  <a href="img/gazebo-3d-views.png"><img src="img/gazebo-3d-views.png" width="900" alt="Gazebo Harmonic 3D 实景：轮曲履带车在煤矿巷道内运行、顶板相机与侧壁相机"></a><br>
  <sub>Gazebo Harmonic 实拍三视角：左为 3D 第三人称追随相机（可见车灯光束、油污区、冒落石块、U29 拱棚与四色管路），右上为顶板相机（可见黄色风筒与拱顶），右下为侧壁相机（可见煤帮、排水沟与碎石）。</sub>
</p>

---

## 1. 一键拉起 3D 联合工作台（Gazebo 3D + RViz2 3D + Foxglove `:8765`）

在本地 RTX 3060 电脑（Ubuntu 或 Windows WSL2/WSLg）运行：

```bash
docker run --rm -it --network host \
  -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
  lunqu-mine-sim:jazzy \
  ros2 launch lunqu_slam_nav sim_3d_studio.launch.py scenario:=complex_oil_rock enable_patrol:=true
```

---

## 2. 四款现成 3D / 参数转换工具怎么用？

| 现成平台 / 工具 | 用来看什么 | 怎么打开 |
| :--- | :--- | :--- |
| **Gazebo Harmonic 3D GUI** | **看 3D 机器人真实物理运行**：鼠标 360° 旋转/缩放、跟随小车观察车轮爬碎石、过油水膜打滑、车灯照射、现场实时拖放新石块测试急停 | 启动 `sim_3d_studio.launch.py` 自动弹出 |
| **RViz2 3D** | **看 3D 机器人模型 + TF 坐标系实时转换 + 激光建图**：直观查看 `map → odom → base_footprint → base_link → laser / top_cam / side_cam / imu_link` 全部 3D 坐标轴与实时 `/scan`、`/map`、`/hazards/costmap_cloud` | 启动 `sim_3d_studio.launch.py` 自动加载 [rviz_mine.rviz](../ros2_ws/src/lunqu_slam_nav/config/rviz_mine.rviz) |
| **Foxglove Studio（最推荐全能看板）** | **一个浏览器/桌面窗口同时看 3D + 3 路相机 + 参数实时转换曲线 + Agent JSON**：内置 3D 面板（URDF/TF/Scan/Map）、Image 面板（`/chase_cam`, `/top_cam`, `/side_cam`）、Plot 面板（拖拽对比 `/wheel/odom` vs `/odometry/filtered` vs `/ground_truth/odom` vs `/imu/data`）、Raw Messages 面板（实时看 `/lunqu/safety/state` 与 `/lunqu/agent/decision`） | 打开 [app.foxglove.dev](https://app.foxglove.dev) 或桌面端 → `Open connection` → 选择 `Foxglove WebSocket` → 填 **`ws://localhost:8765`** |
| **PlotJuggler + `rqt_tf_tree`** | **专查数学参数转换与滑移对比**：把任意两个话题字段（如轮速 `vl/vr`、车速 `vx`、`w_wheel` vs `w_imu`、滑移率）拖进同一坐标系叠加画实时波形；一键导出完整 TF 转换树 | 容器内执行 `ros2 run plotjuggler plotjuggler` 或 `ros2 run rqt_tf_tree rqt_tf_tree` |

---

## 3. 核心参数转换链路速查（可在 Foxglove / PlotJuggler 中逐级核对）

```text
[控制侧]  :8002/cmd (l, r counts/s)  ──÷8860──▶  左右轮速 (vL, vR m/s)  ──W_eff=0.245m──▶  /cmd_vel_nav (vx, wz)
                                                                                                    │
                                                                                      safety_supervisor_node (20 Hz 硬急停/看门狗/滑移限速)
                                                                                                    ▼
[物理侧]  Gazebo DART 4轮接触 + 油水膜 μ(0.16–0.24)  ◀────────────────────────────────────────  /cmd_vel (vx, wz)
               │
               ├──▶ /wheel/odom (原生轮速积分，油水下易漂移)  ──▶ :8002/data (换算回 STM32 vl, vr counts/s)
               ├──▶ /imu/data (100 Hz 真实角速度 & 加速度)   ──▶ EKF (/odometry/filtered, 航向误差 0.10°)
               ├──▶ /scan (6 Hz / 667 束 LD14P) + /imu/data  ──▶ Cartographer SLAM (map→odom→base_footprint, ATE ~7-8 cm)
               └──▶ /chase_cam, /top_cam, /side_cam          ──▶ Foxglove / RViz2 实时 3D 图像与 Phase 2 视觉算法
```
