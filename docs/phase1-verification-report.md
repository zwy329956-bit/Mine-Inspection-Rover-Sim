# Phase 1 实跑验证报告 · 煤矿巷道自主巡检、油水打滑与独立底层安全

> **验证日期**：2026-12-25 · **仿真引擎**：ROS 2 Jazzy + Gazebo Harmonic (`gz-sim`, DART 250 Hz)  
> **复现命令**：`docker run --rm -v $PWD/evaluation/results:/host_results lunqu-mine-sim:jazzy bash /workspace/scripts/run_phase1_benchmarks.sh /host_results`  
> **原始数据**：`evaluation/results/phase1_summary.json`（及三组 JSONL 轨迹日志）

---

## 1. 评审结论逐条落实对照

| 评审决议 | Phase 1 落实结果 | 实跑验证状态 |
| :--- | :--- | :--- |
| **仿真平台：Gazebo 主攻，Isaac Sim 延后，A100 专注训练** | 全部实跑在 Gazebo Harmonic + ROS 2 Jazzy Docker 内完成，无需 GPU 即可复现；补充煤矿井下标志性元素（U29 拱棚、右帮红蓝绿白四色管路、左肩黄色通风风筒、防爆矿灯罩、排水沟、三色顶板离层指示仪），全部采用无碰撞体视觉件保证帧率。 | ✅ 已实跑验证 |
| **履带打滑：四轮等效暂时够用，先验证再升级** | 实测四轮等效模型在煤矸石碎石带与低摩擦油水膜（`μ=0.16–0.24`）下能稳定复现 **39%–75% 瞬时滑移与 81°–83° 轮速航向飘移**，足以支撑 EKF 融合与防滑算法验证；同时排查修复了早期 `3 mm` 油膜碰撞台阶卡轮问题（改薄至 `0.2 mm`）。 | ✅ 已定量验证（当前阶段无需换重型多体履带） |
| **灾害感知：优先做裂缝、油水真实视觉闭环** | 已输出 [Phase 2 真实视觉闭环细则](phase2-vision-closed-loop-plan.md)，定义顶板/侧壁 TinyU-Net 裂缝接入与前视油水反光分割（Colab A100 微调）的接口与验收指标。 | 📋 Phase 2 待开工 |
| **安全架构：Agent 负责研判，底层独立负责停车** | 新增独立底层安全守护节点 [`safety_supervisor_node.py`](../ros2_ws/src/lunqu_patrol/lunqu_patrol/safety_supervisor_node.py)（20 Hz 本地硬联锁：前向雷达/超声 `<0.28–0.30 m` 硬急停、`600 ms` 通信看门狗、IMU-轮速残差独立限速），在 **Agent 完全关闭** 下实测直冲冒落巨石成功刹停。 | ✅ 已独立实跑验证 |
| **开发顺序：自主巡检 → 视觉避险 → 多源灾害 Agent** | 完成 Phase 1 自主巡检节点 [`patrol_mission_node.py`](../ros2_ws/src/lunqu_patrol/lunqu_patrol/patrol_mission_node.py) 与三组定量对比实跑，下一步直入 Phase 2 视觉避险。 | ✅ Phase 1 闭环完成 |

---

## 2. 实跑发现与工程调优复盘（物理建模 + SLAM 抗打滑）

在首轮真实物理跑测中，Gazebo DART 引擎直接暴露出两项极有价值的工程规律（非纸面推演可得）：

1. **油水补丁碰撞体厚度引发的经典力学卡轮效应**：
   - 首轮将油水区碰撞盒设为 `3 mm` 厚且 `μ=0.11`。对半径仅 `32.5 mm` 的履带主动轮，爬越 `3 mm` 垂直台阶所需的理论最小附着系数为 $\mu_{\min} = \tan(\arccos((32.5-3)/32.5)) \approx 0.48$，导致车轮在油膜边缘原地空转（纵向滑移率达 `85.9%`）。
   - **工程修复**：在 [`generate_mine_world.py`](../ros2_ws/src/lunqu_mine_world/lunqu_mine_world/generate_mine_world.py) 中将油水碰撞膜改为 **`0.2 mm` 超薄液膜**（配合合理可通行湿滑摩擦 `μ=0.16 / 0.24`），车轮平滑驶入油水区并呈现真实的滑移与偏航拉偏，不再被人工台阶卡死。
2. **严重打滑下原生轮速 `vx` 对 SLAM 平移的“毒化效应”**：
   - 首轮在原地空转工况下，将未做打滑剔除的轮速 `vx` 喂入 Cartographer 融合（`use_odometry=true`）导致 SLAM 平移误差被拉偏至 **`1.04 m`**；而纯激光雷达凭煤壁与 U29 拱棚约束仍维持 **`4.09 cm` ATE**。
   - **工程修复**：将 [`ld14p_sim_2d_fusion.lua`](../ros2_ws/src/lunqu_slam_nav/config/ld14p_sim_2d_fusion.lua) 升级为**抗打滑 `2D LiDAR + IMU` 融合**（吸收 IMU `0.10°` 级航向稳定性，同时切断轮速空转平移毒化），并让巡检控制器优先采用 SLAM 闭环位姿，融合 ATE 立刻从 **`1.04 m` 骤降至 `0.085 m`（精度提升 12.3×）**。

---

## 3. Phase 1 三组 Gazebo Harmonic 实跑定量结果

<p align="center">
  <a href="img/phase1-sim-benchmark.png"><img src="img/phase1-sim-benchmark.png" width="900" alt="Phase 1 Gazebo Harmonic 煤矿巷道自主巡检、定位消融、油水碎石打滑与独立急停实跑 4 联图"></a><br>
  <sub><strong>图 1 · Phase 1 真实物理仿真定量验证总览</strong>（源码：<code>evaluation/analyze_phase1_benchmarks.py</code>）。<strong>A</strong> 自主巡检避油轨迹（绿）vs 压测直穿轨迹（灰）及各估计器对比；<strong>B</strong> 8.04 m 油水碎石压测中的位置漂移对比（Wheel Odom vs EKF vs Cartographer SLAM）；<strong>C</strong> 穿越碎石群与油水区（蓝底阴影）的实时滑移率与 IMU 偏航滑移残差；<strong>D</strong> 关闭 Agent 后底层独立 <code>HARD_ESTOP</code> 刹停曲线。</sub>
</p>

### 3.1 复杂煤矿巷道自主巡检与定位消融对比（场景：`complex_oil_rock`）

| 测试工况 | 实跑里程 (m) | 碾压油水帧数 | 峰值油水滑移 | 最小前向障碍距 (m) | 原始轮速 `wheel_odom` ATE / 航向 RMSE | `EKF (Wheel+IMU)` ATE / 航向 RMSE | `Cartographer SLAM` ATE RMSE | 碰撞 / 急停次数 |
| :--- | ---: | ---: | ---: | ---: | :---: | :---: | :---: | :---: |
| **`run_fusion_avoid`**<br>（抗打滑 LiDAR+IMU + 开启避油水） | **4.671** | **11 帧**（-94.1%） | **3.04%** | **0.580** | `1.698 m` / `83.51°` | `0.540 m` / **`0.13°`** | **`0.0847 m`**（8.5 cm） | **0 / 0** |
| **`run_pure_oil_stress`**<br>（直穿油水与双巨石压测） | **8.036** | **187 帧** | **39.44%** | **0.593** | `3.587 m` / `81.12°` | `0.217 m` / **`0.10°`** | **`0.0726 m`**（7.3 cm） | **0 / 0** |

**关键量化结论**：
1. **油水避让显著生效**：开启避油水后，小车自动切至干燥右帮侧绕过 `oil_slick_left`（`μ=0.16`），再向左绕过 `boulder_1`，**油水暴露帧数降低 94.1%**（187 → 11 帧），油面峰值滑移从 **39.44% 压低至 3.04%**；
2. **IMU 彻底治好履带/四轮差速航向飘移**：8.04 m 压测中，原始轮速在碎石+油水工况下航向 RMSE 高达 **`81.12°`**、位置误差达 **`3.59 m`**；引入虚拟 IMU 的 EKF 将航向误差压缩 **811×** 至 **`0.10°`**，位置误差缩小 **16.5×** 至 **`0.217 m`**；
3. **煤壁+U29 拱棚约束下的 SLAM 稳定性**：Cartographer 在两组复杂工况中均保持 **`7.3–8.5 cm`** 的绝对轨迹 RMSE，全程绕开多处交错冒落巨石（最小前向净距 `0.58–0.59 m`，**零碰撞**）；
4. **多源 Agent Skills 实跑联动正常**：8.04 m 压测穿越油污、顶板离层、裂缝、积水区时，Agent 按需动态触发了 `assess_water_oil_inrush`、`assess_roof_delamination`、`assess_crack_severity`、`predict_coupled_disaster` 四个 Skill，并输出 `CONTINUE → REROUTE_AVOID → SLOW_INSPECT` 状态切换。

### 3.2 独立底层安全急停验证（`run_estop_verify` · **Agent 完全关闭**）

| 测试条件 | 设定急停阈值 | 触发时刻 | 触发时前向测距 | 最终车速 `v_gt` | 车头距巨石净余量 | 结论 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| 从 `x=3.85, y=-0.45` 以 `0.32 m/s` 直冲 `boulder_1 (4.9, -0.45)`，**`enable_agent:=false`** | `< 0.30 m` | `t = 7.159 s` | **`0.296 m`** | **`0.000 m/s`** | **`0.297 m`** | ✅ 独立触发 `HARD_ESTOP` 安全刹停，零依赖 Agent |

---

## 4. 下一步（Phase 2）直接衔接项

Phase 1（煤矿巷道仿真底座 + 自主巡检 + 独立底层安全 + 四轮油水打滑实测）已形成可复现基线，接下来按评审排期进入 **Phase 2（裂缝、油水真实视觉闭环）**：
1. 接入 `/top_cam/image_raw`、`/side_cam/image_raw` 跑实车 TinyU-Net / 形态学裂缝检测；
2. 启用 `/front_rgbd` 前视相机，开发油水镜面反光/暗湿分割节点（配合 Colab A100 微调），彻底替换掉当前油水避让对 `hazards_gt.json` 坐标的依赖。
