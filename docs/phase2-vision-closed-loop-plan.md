# Phase 2 实施细则 · 真实视觉闭环（裂缝检测 + 油水反光避险）

本细则严格承接架构评审结论：
- **开发顺序**：`Phase 1 自主巡检 + 独立安全层` → **`Phase 2 裂缝与油水真实视觉闭环`** → `Phase 3 多源灾害 Agent`
- **算力分工**：本地 RTX 3060 跑 Gazebo Harmonic 实时渲染与闭环联调；Google Colab A100（200 额度/月）专注视觉模型微调与批量增强训练。

---

## 1. 目标：消除“真值查表”，让真实相机像素驱动避险与取证

| 视觉子链路 | 仿真相机话题 | 算法管线 | 下游闭环动作 |
| :--- | :--- | :--- | :--- |
| **顶板 / 侧壁裂缝视觉闭环** | `/top_cam/image_raw`<br>`/side_cam/image_raw` | 复用实车仓 `xunjianending` 现有 **TinyU-Net ONNX** + 形态学/霍夫结构守卫，输出实时掩膜、最大缝宽 `width_mm` 与置信度 | 写入 `/lunqu/vision/cracks` → 喂给 `assess_crack_severity` Skill 与缺陷归档库 |
| **前视油水/积水视觉避险闭环** | `/front_rgbd/image`<br>`/front_rgbd/depth` | ① 车灯高光镜面反射特征 + 暗湿区域分割（Colab A100 微调轻量 SegFormer / MobileNetV3-UNet ONNX）<br>② 结合相机内外参/深度反投影到地面 `base_footprint` 坐标 | 发布真实视觉检出的 `/hazards/costmap_cloud` → Nav2 / 巡检控制器自动绕避 2D 雷达看不见的油水坑 |

---

## 2. Colab A100（200 额度/月）低消耗训练方案
1. **数据采集（本地 Gazebo 自动巡检录制）**：开启 `enable_cameras:=true` 与 `enable_rgbd:=true`，在多组矿灯亮度（`0.35–0.85`）、雾效浓度（`0.0–0.16`）下自动录制 300–500 帧带地面油水/裂缝投影真值 Mask 的图像集。
2. **Colab A100 微调（单次消耗 < 5 计算单元）**：
   - 将实拍巷道裂缝图（来自 `xunjianending`）与仿真暗光/水渍干扰图混合做域随机化微调；
   - 导出量化/FP32 ONNX 权重，回传本地 ROS 2 视觉节点（CPU/3060 均可 ≥15 FPS 运行，后期可直接部署到 Jetson Orin Nano）。

## 3. Phase 2 验收指标
- 顶板/侧壁裂缝视觉检出率 ≥85%，误报率受结构守卫抑制 ≤2 条/帧；
- 前视油水视觉检出后，Nav2/巡检器在**关闭真值查表（`use_gt_oil_avoid:=false`）**条件下，纯靠相机绕避油水区，碾压油水区采样帧数较盲跑降低 ≥60%。
