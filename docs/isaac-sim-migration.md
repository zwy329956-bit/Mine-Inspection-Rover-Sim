# Gazebo Harmonic → NVIDIA Isaac Sim / Isaac Lab 迁移与光追油水配置指南

本仓库采用**「资产与 ROS 2 话题契约双引擎统一」**设计：
- 在无独显笔记本或 CI 服务器上，用 **ROS 2 Jazzy + Gazebo Harmonic** 快速开发验证 SLAM、Nav2、油水滑移物理和 Agent 决策；
- 在配备 **NVIDIA RTX GPU（建议 RTX 3060 / 4070+，显存 ≥8–12 GB，内存 ≥32 GB）** 的工作站或云主机上，直接把同一套 URDF 与矿道真值清单导入 **NVIDIA Isaac Sim 4.5+**，获得光追级油水反光、低照度暗巷照明、带真值 Mask 的合成裂缝数据以及 **Isaac Lab** 大规模并行强化学习/VLA 能力。

---

## 1. 一键导出轮曲 URDF 并转为 Isaac Sim USD

```bash
# Step 1: 在 ROS 2 环境展开标准 URDF（如需同时导出机械臂，加 enable_arm:=true）
xacro ros2_ws/src/lunqu_description/urdf/lunqu_rover.urdf.xacro \
  use_sim:=false enable_arm:=true > /tmp/lunqu_rover.urdf

# Step 2: 在 RTX 主机上调用 Isaac Sim 自带 Python 转为 USD 资产
~/.local/share/ov/pkg/isaac-sim-4.5.0/python.sh isaac_sim/convert_urdf_to_usd.py \
  --urdf /tmp/lunqu_rover.urdf \
  --out isaac_sim/assets/lunqu_rover.usd
```

---

## 2. 与 Gazebo 完全一致的 ROS 2 话题契约（零修改切引擎）

请按照 `isaac_sim/isaac_ros2_bridge_spec.yaml` 在 Isaac Sim OmniGraph 中配置以下 ROS 2 Bridge 节点，即可直接运行本仓现有的 `lunqu_slam_nav`、`lunqu_hazards` 和 `lunqu_agent`：

| 传感器 / 控制 | 统一 ROS 2 话题 | 消息类型 | 备注 |
| :--- | :--- | :--- | :--- |
| 仿真时钟 | `/clock` | `rosgraph_msgs/msg/Clock` | `use_sim_time:=true` |
| 底盘速度指令 | `/cmd_vel` | `geometry_msgs/msg/Twist` | 接入 Articulation DifferentialController (`wheel_base=0.245`) |
| LD14P 2D 雷达 | `/scan` | `sensor_msgs/msg/LaserScan` | RTX Lidar 设为 6 Hz / 667 beams / `0.12–8.0 m` |
| 虚拟 IMU | `/imu/data` | `sensor_msgs/msg/Imu` | 100 Hz |
| 轮速里程计 | `/wheel/odom` | `nav_msgs/msg/Odometry` | 20 Hz |
| 精确位姿真值 | `/ground_truth/odom` | `nav_msgs/msg/Odometry` | 供 `lunqu_hazards` 与 ATE/RPE 评测 |
| 顶板/侧壁双摄 | `/top_cam/image_raw`, `/side_cam/image_raw` | `sensor_msgs/msg/Image` | 可直接喂给 `xunjianending` 里的 TinyU-Net 裂缝检测 |

---

## 3. 在 Isaac Sim 中强化「油水、石块、暗巷与裂缝」视觉保真度

1. **油水反光与物理摩擦耦合**：
   - 在 `isaac_ros2_bridge_spec.yaml` 中已给出 RTX OmniPBR 参数预设：
     - **油水混合积液**：`roughness=0.06`、`ior=1.46`（呈现油膜镜面反光，配合车头聚光灯会在前视相机上产生真实强反光干扰）；PhysX `PhysicsMaterial` 设 `static_friction=0.12`、`dynamic_friction=0.09`。
     - **矿井涌水池**：`roughness=0.08`、`ior=1.33`、`static_friction=0.22`。
2. **合成带像素级真值的顶板/侧壁裂缝数据集（Replicator）**：
   - 使用 Isaac Sim `omni.replicator` 挂载语义标签 `class:crack`，随机扰动矿灯亮度（`200–1200 lm`）、粉尘雾效和车灯眩光，自动导出 RGB + `semantic_segmentation` Mask，直接补齐现有实机 TinyU-Net 缺少真值标注集计算 P/R/F1 的短板。
3. **Isaac Lab 并行强化学习与 VLA 扩展**：
   - 参考 `isaac_sim/isaac_lab_env_stub.py`，可对地面摩擦系数（`0.10–0.90`）、单侧履带踩油概率（`0.35`）、碎石密度与光照强度做 Domain Randomization，训练高鲁棒越障/防滑策略或采集 VLA 专家示范数据。
