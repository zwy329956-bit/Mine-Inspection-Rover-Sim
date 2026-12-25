# 仿真对比与消融实验方案（面向竞赛答辩与论文）

本仓库内置的 3 套场景与评测脚本（`evaluation/eval_slam_nav.py`）可直接支撑以下 4 组高说服力定量实验：

---

## 实验 1 · 纯 2D LiDAR vs 多传感器融合（LiDAR + EKF Wheel + IMU）SLAM 消融对比
- **场景**：`straight_baseline`（12 m 直巷）与 `complex_oil_rock`（L 弯 + 油水 + 碎石）。
- **对照组**：
  - 基线 A（复现当前实机无 IMU 现状）：`slam_mode:=pure_lidar`（`ld14p_sim_2d.lua`）
  - 融合 B（引入虚拟 IMU + 轮速 EKF）：`slam_mode:=fusion`（`ld14p_sim_2d_fusion.lua` + `ekf_odom_imu.yaml`）
- **核心指标**：绝对轨迹误差 `ATE RMSE (m)`、相对位姿误差 `RPE RMSE (m)`、建图墙体厚度/重影率（对比生成器导出的 `*_gt_map.pgm`）。
- **预期结论**：在长直巷道和油水弯道中，融合 IMU 偏航角速度的 EKF + Cartographer 显著抑制了履带打滑引起的地图拉歪与里程飘移，为实车后续加装低成本 6 轴 IMU 提供直接量化依据。

## 实验 2 · 油水低摩擦区非对称打滑与滑移率监测验证
- **场景**：`complex_oil_rock` 中 `oil_slick_left`（`x=3.4, y=0.35, μ=0.11`）与 `water_pool_mid`（`x=8.6, μ=0.21`）。
- **方法**：以恒定指令 `vx=0.25 m/s` 驶过干地与油水区，对比 `/wheel/odom` 与 `/ground_truth/odom`，记录 `slip_monitor.py` 的纵向滑移率与偏航残差。
- **核心指标**：干地 vs 积水 vs 油污的峰值滑移率、检出延迟（ms）、自动降速后的偏航角偏移量改善幅度。

## 实验 3 · Nav2 几何绕障（石块）+ 语义代价层绕避（油水/冒顶区）对比
- **场景**：`complex_oil_rock`（交错冒落巨石 + 油污区）。
- **对照组**：
  - 仅开启 `/scan` 几何避障（`inject_oil_water_costmap:=false`）—— 能绕过石块，但会直接碾过 2D 雷达不可见的油水坑导致剧烈打滑；
  - 开启 `/hazards/costmap_cloud` 语义代价层（`inject_oil_water_costmap:=true`）—— Nav2 同时绕开巨石与油污区。
- **核心指标**：任务完成率、最小障碍安全距、碾压油水区次数、全程路径长度与耗时。

## 实验 4 · 多源灾害 Agent Skills 按需调用与耦合预警压力测试
- **场景**：`disaster_multimodal` 连续穿越安全起点 → Zone A（油污+石块）→ Zone B（涌水+裂隙耦合突水前兆）→ Zone C（离层+微震+顶板裂缝耦合冒顶高危区）。
- **核心指标**：各区域按需触发的 Skill 组合准确率、单源报警 vs 多源耦合预警的风险分对比、从进入高危区到发布 `EMERGENCY_RETREAT` + Nav2 Keepout + VLA 指令的端到端决策延迟。
