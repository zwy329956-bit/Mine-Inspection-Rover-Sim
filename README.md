<div align="center">
  <h1>Mine Inspection Rover Sim · 轮曲煤矿复杂巷道仿真与具身决策平台</h1>
  <p><strong>复杂矿道 SLAM 建图与自主避障 · 油水/石块物理仿真 · 多源灾害 Agent Skills 动态预测 · 机械臂 VLA &amp; NVIDIA Isaac Sim 迁移套件</strong></p>
  <p>
    <a href="https://github.com/zwy329956-bit/xunjianending"><img alt="Full Rover Repo · xunjianending" src="https://img.shields.io/badge/Real%20Rover-xunjianending-2E6844?style=flat-square"></a>
    <a href="https://github.com/zwy329956-bit/Mine-Inspection-Rover-Raspberry-Pi-5"><img alt="Pi 5 UI & Backend" src="https://img.shields.io/badge/Pi%205%20Stack-Mine--Inspection--Rover--Raspberry--Pi--5-C51A4A?style=flat-square"></a>
    <img alt="ROS 2 Jazzy" src="https://img.shields.io/badge/ROS%202-Jazzy-22314E?style=flat-square">
    <img alt="Gazebo Harmonic" src="https://img.shields.io/badge/Physics-Gazebo%20Harmonic-D97706?style=flat-square">
    <img alt="Isaac Sim Ready" src="https://img.shields.io/badge/RTX%20Upgrade-NVIDIA%20Isaac%20Sim%20%2F%20Lab-76B900?style=flat-square">
    <img alt="Agent + VLA" src="https://img.shields.io/badge/Embodied%20AI-Agent%20Skills%20%2B%20VLA-5C3EE8?style=flat-square">
  </p>
</div>

---

本仓库是「**轮曲（Lunqu）**」煤矿井巷巡检机器人项目的**专用仿真与高阶智能演进仓库**，与实机整车仓 [`xunjianending`](https://github.com/zwy329956-bit/xunjianending) 和树莓派 5 车载软件仓 [`Mine-Inspection-Rover-Raspberry-Pi-5`](https://github.com/zwy329956-bit/Mine-Inspection-Rover-Raspberry-Pi-5) 保持参数与通信契约完全对齐。

面向**复杂环境 SLAM / 自主导航避障**及高水平竞赛「**多源灾害 Agent + 机械臂 VLA 具身智能**」技术拔高路线，本仓一次性搭好从底盘物理仿真、复杂油水石块矿道、多传感器融合导航、灾害 Skill 调度大脑到 Isaac Sim / VLA 升级接口的完整工程骨架：

- **双引擎资产统一（零返工切换）**：以标准 **URDF/Xacro + ROS 2 Jazzy 话题契约** 为核心——在普通电脑/CI 上用 **Gazebo Harmonic** 直接跑通物理、SLAM、Nav2 与灾害闭环；在配备 RTX 显卡的工作站上可经 `isaac_sim/` 一键转 USD 迁入 **NVIDIA Isaac Sim / Isaac Lab** 获取光追油水倒影与大规模并行训练。
- **100% 同步实机标定参数**：车体外形 `0.24 × 0.15 m`、几何轨距 `0.185 m` / 标定有效轨距 `0.245 m`、`8860 counts/m`、LD14P 雷达离地 `0.24 m`（6 Hz / 667 束）、顶板 IMX219 + 侧壁 USB 双摄、前向超声，并内置 `:8002/data` 与 `/cmd` 实车 HTTP 兼容桥。
- **油水 + 石块 + 四类多源灾害参数化生成**：一键生成拱形煤巷、U 型钢支护、低摩擦油水积液区（`μ=0.10–0.22`，真实诱导履带打滑与偏航漂移）、可越碎石与不可越冒落巨石、低照度雾效、顶板离层、微震源与顶板/侧壁裂缝，并同步输出 `*_hazards_gt.json` 与 2 cm/px `*_gt_map.pgm` 建图真值。
- **面向竞赛拔高的 Agent + VLA 预置框架**：内置 5 个标准化灾害判识 **Skill**（离层 / 涌水油水 / 微震 / 裂缝 / 多源耦合动态预测，含 LLM Function Calling JSON Schema 与离线推理兜底），可将高危区动态注入 Nav2 语义代价层自动绕避，并通过 `enable_arm:=true` 与 `lunqu_vla_interface` 衔接后续机械臂与 VLA 具身操控。

---

## 仓库全景结构

```text
Mine-Inspection-Rover-Sim/
├── docker/
│   ├── Dockerfile                    # osrf/ros:jazzy-desktop-full + Cartographer + Nav2 + EKF + rosbridge
│   ├── docker-compose.yml            # 支持本地 X11/WSLg GUI 与无头服务器两种模式一键启动
│   └── entrypoint.sh
├── ros2_ws/src/
│   ├── lunqu_description/            # 实机标定 URDF/Xacro（LD14P / 双摄 / 超声 / IMU / 预留 4-DoF 机械臂挂点）
│   ├── lunqu_mine_world/             # 参数化复杂矿道 SDF + 灾害真值 + 2D GT 地图生成器与 3 套预设场景
│   ├── lunqu_slam_nav/               # Gazebo Bringup、Cartographer(纯雷达 vs 抗打滑 LiDAR+IMU)、EKF、带语义代价层 Nav2
│   ├── lunqu_patrol/                 # 自主巡检避障任务节点 + 独立底层安全守护（20Hz 硬急停/看门狗/IMU滑移限速）
│   ├── lunqu_hazards/                # 四类灾害虚拟传感、油水滑移率监测、Nav2 语义点云注入、:8002 实车兼容桥
│   ├── lunqu_agent/                  # 多源灾害 Agent Skills（离层/涌水/微震/裂缝/耦合预测）与 ROS 2 决策节点
│   └── lunqu_vla_interface/          # Agent + VLA 观测/动作块协议与同步示范轨迹录制器
├── isaac_sim/                        # NVIDIA Isaac Sim 迁移套件（按评审结论延后至视觉与 Agent 闭环后启用）
├── evaluation/                       # Phase 1 定量基准分析/绘图脚本、ATE/RPE 评测与自动化冒烟测试
├── scripts/                          # 世界生成、Docker GUI 启动、端到端无头 CI 与 Phase 1 实跑基准脚本
└── docs/                             # Phase 1 实跑报告、Phase 2 视觉闭环细则、架构路线图与灾害建模说明
```

---

## 内置 3 套煤矿巷道仿真场景（含井下标志性支护与管线）

每条巷道均自动生成 **U29 钢拱棚支护、右帮红/蓝/绿/白四色矿用管路、左肩黄色局部通风风筒、防爆矿灯罩、右帮排水沟、三色顶板离层指示仪、0.2 mm 低摩擦油水膜与冒落煤矸石**：

| 场景名 (`scenario:=`) | 巷道结构与环境特征 | 典型用途 |
| :--- | :--- | :--- |
| `straight_baseline` | 12 m 半圆拱直巷 + U 型钢支护 + 轻度顶板/侧壁裂缝 | 2D LiDAR 建图基线校准（对标实机 2.86 m 模拟巷道升级版） |
| `complex_oil_rock` | **L 型转弯矿道** + 非对称油污低摩擦膜(`μ=0.16`) + 积水池(`μ=0.24`) + 4 处交错冒落巨石 + 28 块碎石 + 煤尘雾效 | **主力实跑场景**：SLAM/EKF 融合消融、油水打滑分析、自主巡检绕石块+避油水验证 |
| `disaster_multimodal` | 16 m 弯道全灾害压力场：Zone A（油污+碎石）→ Zone B（**涌水+裂隙突水前兆耦合**）→ Zone C（**离层+微震+顶板裂缝冒顶高危耦合**） | **竞赛拔高场景**：验证 Agent 动态组合 Skills、多源耦合预警与紧急后撤/重规划 |

<p align="center">
  <a href="docs/img/mine-scenarios-overview.png"><img src="docs/img/mine-scenarios-overview.png" width="880" alt="复杂煤矿巷道与多源灾害仿真基准场景总览"></a><br>
  <sub>程序化生成的 2 cm/px 巷道真值栅格与灾害分布图（由 <code>generate_mine_world.py</code> + <code>render_scenarios_figure.py</code> 自动生成）</sub>
</p>

<p align="center">
  <a href="docs/img/gazebo-3d-views.png"><img src="docs/img/gazebo-3d-views.png" width="880" alt="Gazebo Harmonic 3D 煤矿巷道实景：第三人称追随、顶板相机、侧壁相机"></a><br>
  <sub>Gazebo Harmonic 真实 3D 渲染三视角：3D 轮曲小车（含车灯光束、LD14P、双摄、7 寸屏）行驶在带 U29 拱棚、四色管路、黄色风筒、油污区与冒落石块的煤矿巷道内（详见 <a href="docs/3d-visualization-guide.md">3D 可视化与参数转换调试指南</a>）</sub>
</p>

### Phase 1 实跑验证结果速览（Gazebo Harmonic 真实物理基准）

<p align="center">
  <a href="docs/img/phase1-sim-benchmark.png"><img src="docs/img/phase1-sim-benchmark.png" width="880" alt="Phase 1 自主巡检、定位消融、油水滑移与独立急停实跑结果"></a><br>
  <sub>详见 <a href="docs/phase1-verification-report.md"><strong>Phase 1 实跑验证报告</strong></a>：8.04 m 压测中 IMU-EKF 将航向误差从 <code>81.1°</code> 降至 <code>0.10°</code>，抗打滑 SLAM ATE 稳在 <code>7.3–8.5 cm</code>；避油模式使油水暴露帧数下降 <code>94.1%</code>；无 Agent 独立急停在 <code>0.296 m</code> 处刹停零碰撞。</sub>
</p>

---

## 快速启动（Docker 一键运行）

### 1. 本地 3D 工作台（Gazebo 3D + RViz2 3D + Foxglove `:8765` 一键齐开）

```bash
# 推荐：一次打开 Gazebo 3D、RViz2 3D（含 TF/雷达/建图）并开启 Foxglove WebSocket (:8765)
docker run --rm -it --network host \
  -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
  lunqu-mine-sim:jazzy \
  ros2 launch lunqu_slam_nav sim_3d_studio.launch.py scenario:=complex_oil_rock enable_patrol:=true
```

### 2. 无 GPU 服务器 / 云端一键复现 Phase 1 全部基准测试

```bash
docker build -t lunqu-mine-sim:jazzy -f docker/Dockerfile .
docker run --rm -v "$PWD/evaluation/results:/host_results" lunqu-mine-sim:jazzy \
  bash /workspace/scripts/run_phase1_benchmarks.sh /host_results
```

---

## 详细技术文档索引

- **[3D 可视化与参数转换调试指南（Gazebo / RViz2 / Foxglove / PlotJuggler）](docs/3d-visualization-guide.md)**
- **[Phase 1 实跑验证报告（煤矿巷道自主巡检、油水打滑与独立急停）](docs/phase1-verification-report.md)**
- **[Phase 2 实施细则（裂缝与油水真实视觉闭环 · Colab A100 训练规划）](docs/phase2-vision-closed-loop-plan.md)**
- **[竞赛拔高技术架构与路线图（Agent Skills + 机械臂 VLA）](docs/architecture-roadmap.md)**
- **[复杂巷道工况与四类多源灾害物理/耦合建模说明](docs/hazard-modeling.md)**
- **[Gazebo → NVIDIA Isaac Sim / Isaac Lab 迁移指南（后期启用）](docs/isaac-sim-migration.md)**
- **[竞赛答辩与论文用 4 组定量消融实验方案](docs/experiments-plan.md)**
