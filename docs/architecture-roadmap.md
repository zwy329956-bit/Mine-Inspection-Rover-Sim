# 轮曲煤矿巡检机器人 · 仿真驱动与高水平赛事拔高技术路线

本技术路线严格围绕指导老师提出的「**灾害建模 → 复杂环境仿真 → 多源 Agent Skills 动态预测 → 机械臂 + VLA 具身操控 → 实车迁移**」五阶段闭环设计。

---

## 1. 总体三层解耦架构

```mermaid
flowchart TB
    subgraph L1["Layer 1 · 数字孪生复杂矿道仿真底座（双引擎资产复用）"]
        URDF["lunqu_description<br/>实机标定 URDF/Xacro<br/>(0.185m/0.245m, LD14P, 双摄, IMU, 机械臂挂点)"]
        World["lunqu_mine_world<br/>参数化矿道生成器<br/>(拱形巷道 + 油水低摩擦区 + 碎石/巨石 + 雾效)"]
        GZ["Gazebo Harmonic<br/>零 GPU 即可跑 · ROS 2 Jazzy 原生联调"]
        IS["NVIDIA Isaac Sim / Lab<br/>RTX 光追油水倒影 · 合成裂缝真值 · 并行 RL"]
        URDF --> GZ
        World --> GZ
        URDF -->|"convert_urdf_to_usd.py"| IS
        World -->|"hazards_gt.json + 统一话题契约"| IS
    end

    subgraph L2["Layer 2 · 复杂环境 SLAM、自主避障与多源灾害感知"]
        EKF["robot_localization EKF<br/>(Wheel vx + IMU yaw 抗油水打滑)"]
        SLAM["Cartographer 2D SLAM<br/>(pure_lidar 基线 vs fusion 融合消融)"]
        NAV["Nav2 自主导航与双层避障<br/>(/scan 几何石块 + /hazards/costmap_cloud 语义油水/灾害)"]
        HZ["lunqu_hazards<br/>顶板离层 / 涌水油水 / 微震 / 裂缝 + 滑移率监测"]
        BR["rover_http_bridge (:8002)<br/>100% 兼容实机 sensor_reader.py API"]
    end

    subgraph L3["Layer 3 · 拔高核心：多源灾害 Agent Skills + 机械臂 VLA"]
        AG["lunqu_agent 大脑调度器<br/>按感知场景动态组合工具 + 耦合灾害预测"]
        SK["5 大判识 Skills<br/>离层 / 涌水油水 / 微震 / 裂缝 / 耦合动态预测"]
        VLA["lunqu_vla_interface<br/>自然语言任务指令 -> 移动底盘 + 4-DoF 机械臂动作块"]
        AG <--> SK
        AG -->|"/lunqu/agent/keepout_zones"| NAV
        AG -->|"/lunqu/vla/task_goal"| VLA
    end

    GZ --> EKF & SLAM & HZ & BR
    IS -.->|"同一套 ROS 2 Topic"| EKF & SLAM & HZ
    EKF --> SLAM & NAV
    HZ -->|"/lunqu/hazards/telemetry"| AG
```

---

## 2. 老师两点“拔高”建议在本仓的工程落点

### 拔高点 1 · 多源灾害 Agent（Skill 工具组合 + 动态预测）
- **痛点**：传统巡检机器人只有单传感器阈值报警（比如“只看裂缝宽度”或“只看水位”），在煤矿井下极易误报/漏报，更无法预测“微震加剧 + 顶板离层加速 + 顶板裂隙扩张”导致的**冒顶耦合失稳**或“裂隙导水 + 涌水增强”导致的**突水前兆**。
- **本仓实现**（`ros2_ws/src/lunqu_agent`）：
  - 将四类专业灾害判识封装为标准化 **Tool/Skill**（附完整 JSON Schema，支持接入 Gemini / Qwen / DeepSeek / Ollama Function Calling，并内置无网/离线确定性物理推理兜底）：
    1. `assess_roof_delamination`（顶板离层量、速率、锚杆受力 + 失稳 ETA 预测）
    2. `assess_water_oil_inrush`（涌水量、电导率、油水摩擦系数 μ、实时轮速滑移率）
    3. `assess_microseismic`（微震能量、主频低频化、频次爆发、Gutenberg-Richter $b$ 值下降）
    4. `assess_crack_severity`（顶板/侧壁裂缝宽度、日扩展速率、顶板加权）
    5. `predict_coupled_disaster`（非线性多源耦合动态预测，输出 `CONTINUE / SLOW_INSPECT / REROUTE_AVOID / EMERGENCY_RETREAT`）
  - **决策闭环**：Agent 判出 `REROUTE_AVOID` 或 `EMERGENCY_RETREAT` 时，自动向 `/lunqu/agent/keepout_zones` 注入语义禁行区，触发 Nav2 局部/全局重规划绕开油水坑或危险冒顶段！

### 拔高点 2 · 机械臂 + Agent + VLA 具身智能路线
- **技术衔接**：
  1. **机械结构预留**：`lunqu_rover.urdf.xacro` 已在车体前上甲板预留 `arm_mount_link` 法兰，并通过 `enable_arm:=true` 参数挂载 4 自由度轻型巡检机械臂宏（`inspection_arm_stub.xacro`），支持后续直接替换为真实选型机械臂（如 SO-100 / Piper / RM65 缩比臂）。
  2. **分层控制范式（System 2 + System 1）**：
     - **System 2（慢思考 · Disaster Agent）**：负责多源灾害推理、工具组合调用与任务级规划，输出自然语言子任务指令（例如：“前方发现高危油水打滑区，绕行至干爽巷帮并伸出机械臂探头复测裂缝深度”）。
     - **System 1（快执行 · Nav2 + VLA 策略）**：大尺度巷道自主移动由成熟的 **Nav2 + EKF** 负责安全保证；到点后的精细操作任务（操作阀门、布设微震/离层贴片传感器、拨开小碎石、探头抵近顶板/侧壁复测）交给 **VLA 策略**（OpenVLA / LeRobot / π0 / Isaac-GR00T）输出连续动作块。
  3. **数据飞轮**：`lunqu_vla_interface/episode_recorder.py` 已内置同步轨迹录制节点，在仿真里遥控或自动执行巡检任务即可直接沉淀 `(图像, 状态, 灾害上下文, 语言指令, 动作)` 训练轨迹。

---

## 3. 分阶段实施里程碑（面向国赛/高水平竞赛）

| 阶段 | 目标与交付物 | 推荐运行环境 |
| :--- | :--- | :--- |
| **Phase 1（已完成骨架）** | 实机标定 URDF + 3 套复杂矿道（直巷 / 油水碎石 L 弯 / 多源耦合灾害）+ Cartographer 纯雷达 vs IMU-EKF 融合 + Nav2 避障 + 5 大灾害 Agent Skills + `:8002` 实车兼容桥 | 任意 Linux / WSL2 / Docker（无 GPU 可跑） |
| **Phase 2（2–4 周）** | 在 `complex_oil_rock` 与 `disaster_multimodal` 上完成全部定量消融实验（ATE/RPE、油水滑移率、语义绕障成功率），并在 RTX 显卡主机上迁入 **Isaac Sim** 渲染光追油水与合成裂缝数据集 | 本地或云端 RTX GPU 主机（≥8–12 GB 显存） |
| **Phase 3（4–8 周）** | 启用 `enable_arm:=true`（或接入实选机械臂 URDF），在 Isaac Sim / Isaac Lab 中完成 1–2 个典型井下操控任务（如“自动放置警示/监测标”或“阀门/开关操作”）的 VLA 微调与仿真演示，并把经过验证的 EKF + 导航 + Agent 决策模块回迁至树莓派 5 实车 | RTX GPU 训练 + 树莓派 5 / 边缘算力盒实机验证 |
