# 煤矿井下复杂工况与四类多源灾害建模说明

本仓库围绕煤矿巷道实际痛点与指导老师建议，对**环境物理工况（油水/石块/低照度粉尘）**与**四类多源灾害（顶板离层、涌水/油水、微震、裂缝）**建立了可参数化、可定量评测的仿真与判识模型。

---

## 1. 复杂巷道物理环境建模（`lunqu_mine_world`）

1. **拱形巷道与 U 型钢支护结构**：
   - 相比光滑平直墙壁（易造成 2D LiDAR 沿巷道纵向退化），生成器沿巷道周期布设支护立柱、顶梁与随机煤壁凸起，既符合真实煤矿井巷形态，又为 SLAM 提供可控的几何特征密度。
2. **油水 / 积水低摩擦物理补丁**：
   - 干岩/硬化地面默认摩擦系数 `μ = 0.86–0.90`；
   - 矿井积水区 `μ = 0.18–0.22`，油水混合区 `μ = 0.10–0.13` 并附带侧向滑移参数 `slip1/slip2`。
   - 当小车单侧履带压过非对称油污区（如 `complex_oil_rock.yaml` 中 `x = 3.4 m, y = 0.35 m`）时，在 Gazebo DART 物理引擎中会自然产生**轮速虚高与偏航拉偏**，可直接验证 EKF 融合与防滑控制效果。
3. **石块与碎石分级建模**：
   - **可越过碎石群（Gravel）**：高度 `10–24 mm`，诱导车身俯仰/横滚抖动与 IMU 振动噪声；
   - **不可越过冒落巨石（Boulder）**：高度 `320–380 mm`（切入离地 `240 mm` 的 LD14P 激光扫描面），强制触发 Nav2 局部/全局避障绕行。

---

## 2. 四类灾害传感模型与 Agent 判识阈值（`lunqu_hazards` & `lunqu_agent`）

| 灾害类型 | 仿真感知输入量 | WATCH (1) | WARNING (2) | CRITICAL (3) | 对应 Skill |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **顶板离层** | 离层量 `separation_mm`、速率 `rate_mm_per_hr`、锚杆拉力 `kN` | ≥15 mm 或 ≥1.0 mm/h | ≥30 mm 或 ≥3.0 mm/h | ≥55 mm 或 ≥8.0 mm/h | `assess_roof_delamination` |
| **涌水 / 油水** | 涌水量 `inflow_lpm`、电导率、摩擦 `μ`、实测轮速滑移率 | `μ≤0.30` 或滑移 ≥15% | `μ≤0.15` 或涌水 ≥8 L/min 或滑移 ≥30% | 涌水 ≥20 L/min 或风险分 ≥0.78 | `assess_water_oil_inrush` |
| **微震前兆** | 微震能量 `energy_j`、主频 `Hz`、频次 `/min`、$b$ 值 | ≥200 J 或 ≥2/min | ≥800 J 或 `b≤0.70` | ≥3000 J 或 (`b≤0.55` 且频次 ≥10/min) | `assess_microseismic` |
| **顶板/侧壁裂缝** | 裂缝面（顶板 1.25× 加权）、宽度 `mm`、日扩展 `mm/d` | 宽 ≥2.0 mm | 宽 ≥5.0 mm 或日扩展 ≥1.2 mm/d | 顶板宽 ≥9.0 mm 或日扩展 ≥3.5 mm/d | `assess_crack_severity` |

---

## 3. 多源耦合动态风险预测规则（`predict_coupled_disaster`）

当同一巡检位置触发 ≥2 类异常时，Agent 自动组合调用对应 Skills 后再调用 `predict_coupled_disaster`：

1. **冒顶高危耦合（`ROOF_COLLAPSE_COUPLING`）**：`顶板离层 ≥ WARNING` 且 `微震 ≥ WARNING`（若叠加 `顶板裂缝 ≥ WARNING` 风险再加权 +0.35）→ 立即升级为 `CRITICAL` 并下发 **`EMERGENCY_RETREAT`** + Nav2 禁行区 + VLA 警戒后撤指令。
2. **裂隙导水突水前兆（`WATER_INRUSH_PRECURSOR`）**：`涌水 ≥ WARNING` 且 (`裂缝 ≥ WARNING` 或 `离层 ≥ WARNING`) → 风险加权 +0.22，触发 **`REROUTE_AVOID`** 或 **`EMERGENCY_RETREAT`**。
3. **油水低附着叠加逃生受阻（`TRACTION_ESCAPE_HAZARD`）**：`路面 μ ≤ 0.15` 且处于离层/微震监测区 → 风险加权 +0.15，提前强制降速并绕离湿滑面。
