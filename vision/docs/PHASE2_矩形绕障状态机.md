# 第二阶段：矩形障碍折线绕障 — 方案与状态机设计

> 平台：RDK X5 + YDLIDAR X3 + Sonix USB 摄像头 + Wheeltec C30D 四驱  
> 更新：2026-07-06  
> **本方案不使用 Nav2**；以 **雷达几何绕障为主**，IMU 精确转弯，摄像头作辅助  
> **状态：代码已实现（P2-1～P2-5），待实车验收**

---

## 一、阶段目标

### 1.1 要做什么

小车沿 **固定航向 θ0** 慢速直线行驶；正前方出现 **矩形障碍物**（纸箱等）时：

1. 自动 **贴边折线绕障**（多次 IMU 闭环转 90° + 短距直行）  
2. **完全绕过后** 转回原航向 θ0  
3. 继续沿 **原直线方向** 前进（尽量不偏航、不永久偏离原路线）

### 1.2 不做什么（本阶段范围）

| 不在本阶段 | 说明 |
|------------|------|
| Nav2 全局规划 | 后续可选模块 |
| 实时 SLAM 建图 | 仅需 `/scan`，可不启 `slam_toolbox` |
| 任意形状障碍 | 先验收 **单个矩形 / 纸箱** |
| 摄像头主导绕障 | 几何由 **雷达** 决策；相机作兜底与感知增强 |

### 1.3 验收标准（实车执行）

| 检查项 | 标准 |
|--------|------|
| 直线巡航 | 无障碍时保持 θ0，线速度约 0.03～0.05 m/s |
| 发现障碍 | 前方 `d_front < D_detect` 时停车，不碰撞 |
| 选边绕障 | 自动选择左绕或右绕（空间较大一侧） |
| 折线绕完 | 单个矩形障碍完整绕过，无卡死 |
| 恢复航线 | 绕障结束后航向回到 θ0 ±3°，继续直行 |
| 转弯精度 | 每段 90° 使用 Phase 1 `imu_yaw` 闭环，误差约 ±1° |
| 摄像头（可选） | Phase 1 离焦紧急停可并行，不替代雷达主逻辑 |

---

## 二、方案评判与传感器分工

### 2.1 为什么需要雷达

绕障要解决的是 **几何问题**：障碍在左还是右、侧面离多远、是否已经绕到障碍后方、这一段直行该不该停。  
Phase 1 摄像头 **S_blur** 仅在约 **15 cm** 离焦时有效，**无法**支撑多段折线绕障。

| 能力 | 雷达 `/scan` | 摄像头 Phase 1 | IMU `/imu` | 里程计 `/odom` |
|------|-------------|----------------|------------|----------------|
| 前方障碍检测（0.3～1.5 m） | ✅ 主 | ❌ 仅 ~15 cm | — | — |
| 左 / 右哪边更空 | ✅ 主 | ❌ | — | — |
| 贴边距离保持 | ✅ 主 | ❌ | — | — |
| 是否已绕过障碍前端 | ✅ 主 | ❌ | — | ⚠️ 辅助 |
| 转 90° 精确 | — | — | ✅ 主 | ⚠️ 辅助 |
| 记录原航向 θ0 | — | — | ✅ | ✅ |
| 紧急兜底停车 | ⚠️ 补充 | ✅ 离焦 | — | — |
| 感知不确定性 U（可选） | — | ✅ 后续 YOLO+U | — | — |

### 2.2 与「具身智能自适应感知」的关系

- **本阶段主故事**：规则几何绕障 + IMU 精确执行（可靠 demo）  
- **摄像头角色**（不抢雷达几何主位）：  
  - 并行 **离焦紧急停**（`blur_calib.yaml`，Phase 1 已实现）  
  - 后续可在 **角点 / 停稳后** 拍一帧算 **U**，作为「主动观测」答辩素材  
- **雷达角色**：折线状态机全部 **距离 / 扇区** 判断  

答辩表述建议：  
> 雷达保证安全几何绕障；视觉不确定性驱动主动观测与紧急兜底，二者分层融合。

---

## 三、运动示意（右绕单矩形）

原直线方向 θ0 水平向右；障碍在正前方；选择 **从右侧贴边绕**：

```text
  θ0 巡航 ──────────────────────────────►

              ┌─────────┐
              │ 障碍物  │
         ①───►│         ├──②──►
              │         │      │
              └─────────┘      ③
                               │
                               ▼ ④
  θ0 恢复 ─────────────────────────────►
         ⑤（回到原车道后继续）
```

| 段 | 动作 | 结束条件（雷达为主） |
|----|------|----------------------|
| ① | 发现障碍，停车，选边 | `d_front < D_detect` |
| ② | IMU 转 90°（切入贴边） | yaw 到达 |
| ③ | 慢速前进（贴右侧） | 角点 / 前方几何变化 |
| ④ | IMU 再转 90° | yaw 到达 |
| ⑤ | 慢速前进（沿障碍长度） | 前方扇区无障碍 |
| ⑥ | IMU 再转 90° | yaw 到达 |
| ⑦ | 慢速前进（回到原车道） | 横向恢复 / 前方开阔 |
| ⑧ | IMU 转回 θ0 | yaw 到达 |
| ⑨ | `CRUISE_STRAIGHT` | — |

左绕时转向符号相反，状态机对称。

---

## 四、状态机定义

### 4.1 状态列表

```text
CRUISE_STRAIGHT      # 沿 θ0 直行
DETECT_STOP          # 前方有障，停车
CHOOSE_SIDE          # 比较左右空间
TURN_90              # 通用：IMU 闭环转 90°（子目标角存在状态里）
CREEP_FORWARD        # 通用：慢速短距直行（参数：跟哪条边）
RESUME_ALIGN         # 最后一次转回 θ0
DONE / CRUISE_STRAIGHT
```

实现时可用 **枚举 + 子阶段计数**（第 1～4 次转弯）避免状态爆炸。

### 4.2 状态转移（Mermaid）

```mermaid
stateDiagram-v2
    [*] --> CRUISE_STRAIGHT
    CRUISE_STRAIGHT --> DETECT_STOP: d_front < D_detect
    DETECT_STOP --> CHOOSE_SIDE: 已停车
    CHOOSE_SIDE --> TURN_90: 选定 left/right
    TURN_90 --> CREEP_FORWARD: |Δyaw|≥90°−tol
    CREEP_FORWARD --> TURN_90: 本段雷达结束条件满足\n且 turn_count < 4
    CREEP_FORWARD --> RESUME_ALIGN: turn_count == 3 且本段结束
    RESUME_ALIGN --> CRUISE_STRAIGHT: yaw == θ0
    CRUISE_STRAIGHT --> [*]
```

### 4.3 四次转弯含义（右绕示例）

| turn_count | 转弯后车头朝向 | 紧随 CREEP 含义 |
|------------|----------------|-----------------|
| 1 | 相对 θ0 顺时针 90° | 贴障碍右侧向前走 |
| 2 | 与 θ0 平行（同向） | 沿障碍长度向前 |
| 3 | 相对 θ0 逆时针 90° | 离开障碍侧向，回到原车道 |
| 4 | 转回 θ0 | 无蠕行或极短蠕行 |

---

## 五、雷达扇区与变量（核心算法）

在 `base_footprint` 或 `laser` 坐标系下处理 `/scan`（与建图栈一致）。

### 5.1 扇区定义（建议初值，可标定）

| 变量 | 角度范围（相对车头 0°） | 聚合方式 | 用途 |
|------|-------------------------|----------|------|
| `d_front` | −15° ～ +15° | **min** | 正前方最近障碍 |
| `d_left` | +15° ～ +90° | **min** 或平均 | 左侧空间 |
| `d_right` | −90° ～ −15° | **min** 或平均 | 右侧空间 |
| `d_side_follow` | 绕障时靠障碍一侧 ±30° | **min** | 贴边距离 |

过滤：`range_min < r < range_max` 且非 `inf` / `nan`。

### 5.2 阈值（`config/rect_detour.yaml` 计划）

| 参数 | 建议初值 | 含义 |
|------|----------|------|
| `D_detect` | 0.60 m | 进入绕障 |
| `D_clear` | 0.80 m | 前方扇区认为「无障碍」 |
| `D_side_target` | 0.30 m | 贴边目标距离 |
| `D_side_min` | 0.18 m | 再近则停 / 微转 |
| `D_side_max` | 0.50 m | 离边太远可微调 |
| `choose_side_margin` | 0.15 m | 左绕 vs 右绕差值 |
| `creep_linear_x` | 0.03 m/s | 绕障蠕行速度 |
| `cruise_linear_x` | 0.05 m/s | 直线巡航速度 |

### 5.3 选边规则

```text
若 d_left > d_right + choose_side_margin → 左绕（side = LEFT）
否则若 d_right > d_left + choose_side_margin → 右绕（side = RIGHT）
否则 → 默认右绕（或停车报警人工介入）
```

### 5.4 各 CREEP 段结束条件

| 段 | 结束条件（满足任一可结合防抖 N 帧） |
|----|-------------------------------------|
| CREEP_1（贴边） | 侧向 `d_side_follow` 稳定；且前方 `d_front` 突然变大（角点）；或超时保护 |
| CREEP_2（沿长度） | `d_front > D_clear` 持续 N 帧（已越过障碍前缘） |
| CREEP_3（回到车道） | `d_front > D_clear` 且 `d_side_follow > D_side_max`（已离开障碍侧面）；或 odom 横向偏移达标 |

**禁止** 仅用固定时间走直线——障碍尺寸一变就失败。

---

## 六、IMU 与航向管理

### 6.1 记录原航向 θ0

- 进入 `CRUISE_STRAIGHT` 时，从 `/imu` 四元数记录 `theta0`  
- 每次 `TURN_90` 使用 Phase 1 已验收的 **`imu_yaw` 闭环**（`camera/imu_turn.py`）  
- 配置继承 `blur_calib.yaml` 中 `turn_mode / turn_tolerance_deg / turn_coast_deg`

### 6.2 四次转弯目标角（右绕示例）

```text
θ1 = θ0 − 90°   # 或 +90°，与底盘 angular.z 符号在实现时统一标定一次
θ2 = θ0
θ3 = θ0 + 90°
θ4 = θ0
```

**实现前必须做一次「空场转 4×90°」**，确认 IMU 正方向与 `cmd_vel.angular.z` 符号与左/右绕一致。

### 6.3 与 Phase 1 的复用

| 模块 | 路径 | 用途 |
|------|------|------|
| IMU 转弯 | `camera/imu_turn.py` | 每段 90° |
| 转弯单测 | `camera/scripts/test_imu_turn_90.sh` | 验收 IMU |
| 离焦紧急停 | `camera/scripts/blur_forward_avoidance.py` | 可选并行 |

---

## 七、摄像头（可选并行）

不驱动折线主状态机，仅：

| 模式 | 行为 |
|------|------|
| **紧急兜底** | `S_blur < s_blur_stop` → 强制 `cmd_vel=0`（最高优先级） |
| **主动观测（后续）** | 在 `DETECT_STOP` 或角点停稳后拍一帧，算 U；U 高则先转头再续状态机 |

---

## 八、软件架构（已实现）

```text
camera/
├── config/
│   ├── blur_calib.yaml              # Phase 1（IMU 转弯参数）
│   └── rect_detour.yaml             # 雷达阈值与速度
├── scan_geometry.py                 # /scan 扇区、d_front...
├── imu_turn.py                      # IMU 闭环转弯
└── scripts/
    ├── rect_detour_node.py          # 主状态机 ROS2 节点
    ├── scan_geometry_monitor.py     # P2-1 扇区打印
    ├── run_rect_detour_test.sh      # 一键绕障
    ├── run_scan_geometry_test.sh    # 扇区验证
    └── test_imu_turn_90.sh          # IMU 单测
```

**话题接口**

| 话题 | 方向 | 说明 |
|------|------|------|
| `/scan` | 订阅 | 绕障主传感器 |
| `/imu` | 订阅 | θ0、90° 闭环 |
| `/cmd_vel` | 发布 | 与底盘驱动一致 |
| `/rect_detour/state` | 发布 | 当前状态，便于调试 |

---

## 九、终端操作

### 9.1 前置条件

- 底盘 USB `/dev/ttyACM0`，雷达 `/dev/ttyUSB0`（或 `car_ports.env`）  
- Phase 1 摄像头焦距已固定（若开紧急兜底）  
- 场地：至少 2 m 直线通道；**单个**矩形纸箱约 30～50 cm 宽  

### 9.2 分步验证（建议按顺序）

**Step 0 — 雷达 live**

```bash
# 终端 1：底盘（发布 TF / odom / imu）
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_chassis.sh

# 终端 2：雷达
/root/workspace/ydlidar_ws/scripts/run_ydlidar_sdk.sh

# 终端 3：看 scan
/root/workspace/ydlidar_ws/scripts/run_verify_lidar.sh
# 或: ros2 topic echo /scan --once
```

**Step 1 — 扇区测距（P2-1）**

```bash
bash /root/workspace/camera/scripts/run_scan_geometry_test.sh
```

将纸箱放车前，确认 `d_front` 在约 0.55 m 时显示 `[STOP]`。

**Step 2 — IMU 转 90°（Phase 1 已验收，可复测）**

```bash
bash /root/workspace/camera/scripts/test_imu_turn_90.sh
```

**Step 3 — 完整矩形绕障**

```bash
# 终端 1
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_chassis.sh

# 终端 2
/root/workspace/ydlidar_ws/scripts/run_ydlidar_sdk.sh

# 终端 3：先 dry-run 看状态，再实车
bash /root/workspace/camera/scripts/run_rect_detour_test.sh dry
bash /root/workspace/camera/scripts/run_rect_detour_test.sh run

# 调试状态
ros2 topic echo /rect_detour/state
```

**Step 4 — 可选：并行摄像头紧急兜底**

```bash
# 终端 4（与 Step 3 并行）
bash /root/workspace/camera/scripts/run_blur_forward_test.sh forward
```

### 9.3 停止

```bash
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/stop_car.sh
```

---

## 十、分阶段实现计划（开发用）

| 步骤 | 内容 | 产出 | 状态 |
|------|------|------|------|
| P2-1 | `scan_geometry.py` + 打印 `d_front/d_left/d_right` | 验证扇区 | ✅ |
| P2-2 | `CRUISE` + `d_front < D_detect` 停车 | 检测停 | ✅ |
| P2-3 | 集成 `imu_turn.py` 单次 90° | 转准 | ✅ |
| P2-4 | `CHOOSE_SIDE` + 第一次 `TURN+CREEP` | 贴边 | ✅ |
| P2-5 | 完整 3 弯状态机 + 回 θ0 | 完整绕障 | ✅ 待实车 |
| P2-6 | 可选离焦 emergency + 日志 | 与 Phase 1 融合 | 未做 |
| P2-7 | 写 `PHASE2` 验收记录 | 收官 | 待实车 |

---

## 十一、风险与对策

| 风险 | 对策 |
|------|------|
| 障碍非矩形 / 斜放 | 先正对放置；扇区规则对斜向仍部分有效 |
| 里程计漂移 | 蠕行结束以 **雷达** 为准，不以纯 odom 距离 |
| 左绕 / 右绕与 IMU 符号反 | 实现前空场标定一次转向符号 |
| 雷达噪声导致抖动 | 连续 N 帧（如 3）满足才切换状态 |
| 贴边太近碰撞 | `D_side_min` 硬停；摄像头离焦兜底 |
| 绕完回不到原直线 | 以 **θ0 IMU** 为准；横向用 CREEP_3 雷达条件 |

---

## 十二、与 Nav2 / SLAM 的后续关系

本方案 **刻意不用 Nav2**，用于验证「雷达几何 + IMU + 规则状态机」。

| 后续模块 | 关系 |
|----------|------|
| `slam_toolbox` + `/map` | 探索建图、前沿点（方案 B） |
| Nav2 | 已知地图定点导航；**绕障逻辑可保留为局部 fallback** |
| 视觉 U + YOLO | 主动观测、探索决策层 |

---

## 十三、参考文档

| 文档 | 路径 |
|------|------|
| Phase 1 收官 | `camera/docs/PHASE1_视觉避障操作指南.md` |
| IMU / 底盘标定 | `workplace_qing/docs/MODIFICATIONS.md` |
| 建图终端 | `RDK_X5_WHEELTEC_Motor_Test/RDK建图终端操作指南.md` |
| 竞赛原架构 | `camera/embodied_competition/docs/项目完整进度与YDLIDAR_X3_Pro_SLAM计划.md` |

---

**下一步**：按第九节 Step 1→3 实车验收；根据日志微调 `rect_detour.yaml` 阈值，并在本文件补充「实测阈值」章节。
