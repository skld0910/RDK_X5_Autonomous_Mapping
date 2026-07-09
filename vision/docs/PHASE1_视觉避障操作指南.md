# 第一阶段：摄像头离焦避障 — 操作与验收指南

> 平台：RDK X5 + Sonix USB 摄像头 + Wheeltec C30D 四驱底盘  
> 更新：2026-07-06  
> **本阶段不使用雷达 / SLAM / YOLO**

---

## 一、阶段目标与验收标准

### 目标

小车仅依靠 **固定焦距 USB 摄像头** 的 **清晰度（S_blur）** 判断前方障碍物距离：

1. 慢速前进  
2. 障碍物约 **15 cm** 时自动停车（离焦变模糊）  
3. 停车后 **IMU 闭环转 90°**（物理角度误差约 ±1°）

### 验收标准（已通过）

| 检查项 | 标准 |
|--------|------|
| 静态标定 | 60 cm S_blur≈396；30 cm≈297；15 cm≈30 |
| 动态停车 | 前进至约 15 cm 触发 `S_blur<45`，30 cm 不停车 |
| 转弯精度 | `test_imu_turn_90.sh` 完成，IMU yaw 误差约 ±1° |
| 传感器 | 仅摄像头 + 底盘 `/imu`，**无雷达** |

---

## 二、原理简述

### 2.1 离焦检测（不用 YOLO）

- **S_blur**：拉普拉斯方差，越大越清晰（`uncertainty_core.blur_score`）
- 焦距**一次性调好固定**，运行时不再调节
- 障碍物变近 → 离焦 → S_blur 下降 → 低于阈值停车

```
U 融合公式（本阶段未用于停车）:
  U = w_det·(1−C_det) + w_blur·(1−S_blur_norm) + ...
本阶段 trigger.mode = s_blur_only，只看 S_blur
```

### 2.2 转弯（IMU 闭环）

- 订阅底盘 `/imu` 四元数 **yaw**（Mahony `SAMPLING_FREQ=20` + 真实 `dt`，与 `workplace_qing` 一致）
- `turn_mode: imu_yaw`：转到 90° ±0.8° 内停车
- `turn_coast_deg: 3.3`：提前发停转，补偿惯性滑移

---

## 三、硬件准备

| 项目 | 说明 |
|------|------|
| 摄像头 | Sonix USB `0c45:6360`，直插 RDK **`/dev/video0`** |
| 底盘 | USB `/dev/ttyACM0`，4WD 使能 ON，电池 ≥11V |
| 障碍物 | 白色纸板 / 纸盒，高对比 |
| 焦距 | **上电前调好，运行中勿动** |
| 勿用 | 2560×1440 采帧（会超时）；OpenCV 连续读（易 timeout） |

---

## 四、目录与配置文件

```
camera/
├── config/blur_calib.yaml      # 标定数据 + 触发/运动参数（主配置）
├── scripts/
│   ├── camera_check.sh         # 摄像头单帧自检
│   ├── blur_calibrated_check.py# 标定版 S_blur 判定
│   ├── test_imu_turn_90.sh     # 单独测 IMU 转 90°
│   └── run_blur_forward_test.sh# 完整动态验证入口
├── imu_turn.py                 # IMU 闭环转弯逻辑
├── capture_util.py             # v4l2 采帧（~1.8 Hz）
└── docs/PHASE1_视觉避障操作指南.md  # 本文
```

---

## 五、操作流程（分步）

### Step 0：物理调焦（一次性）

1. 摄像头固定在车体，拧紧后不再动  
2. 正前方放障碍物，距离约 **30 cm**  
3. 旋转镜头对焦环，使边缘最清晰  
4. 验证：60 cm 仍清晰，15 cm 明显更糊  

### Step 1：摄像头自检

```bash
bash /root/workspace/camera/scripts/camera_check.sh
```

期望：`[OK] v4l2 MJPEG 640x480`，并打印 `S_blur` / `U`。

**静态三点标定**（车不动，移动障碍物）：

```bash
# 60 cm
bash /root/workspace/camera/scripts/camera_check.sh
python3 /root/workspace/camera/scripts/blur_calibrated_check.py --label far_60cm

# 30 cm（应显示「继续行驶」）
bash /root/workspace/camera/scripts/camera_check.sh
python3 /root/workspace/camera/scripts/blur_calibrated_check.py --label mid_30cm

# 15 cm（应显示「触发停车」）
bash /root/workspace/camera/scripts/camera_check.sh
python3 /root/workspace/camera/scripts/blur_calibrated_check.py --label near_15cm
```

实测参考值（已写入 `blur_calib.yaml`）：

| 距离 | S_blur |
|------|--------|
| 60 cm | 396.4 |
| 30 cm | 296.7 |
| 15 cm | 30.1 |

### Step 2：采帧频率测试（可选）

```bash
bash /root/workspace/camera/scripts/run_blur_forward_test.sh monitor
```

稳态应 **1.5～2.0 Hz**（v4l2 640×480）。

### Step 3：单独测 IMU 转 90°

```bash
# 终端 1 — 底盘
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_chassis.sh

# 终端 2 — 转弯测试
bash /root/workspace/camera/scripts/test_imu_turn_90.sh
```

期望日志：

```text
转弯完成: IMU yaw +89.x° (目标 +90.0°, 误差 ±1.x°)
```

### Step 4：完整动态验收（第一阶段收官）

```bash
# 终端 1 — 底盘（不用雷达、不用 EKF）
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_chassis.sh

# 终端 2 — 前进 + 15cm 停车 + 转 90°
bash /root/workspace/camera/scripts/run_blur_forward_test.sh forward
```

**场景布置**：

- 障碍物固定在车前 **>60 cm**  
- 启动后小车慢速前进（0.03 m/s）  
- S_blur 降至 **45 以下** → 停车 → IMU 左转 90°  

仅停车、不转弯：

```bash
bash /root/workspace/camera/scripts/run_blur_forward_test.sh forward -- --no-turn
```

---

## 六、终端命令速查

| 用途 | 命令 |
|------|------|
| 摄像头自检 | `bash /root/workspace/camera/scripts/camera_check.sh` |
| 标定判定 | `python3 /root/workspace/camera/scripts/blur_calibrated_check.py --label near_15cm` |
| 采帧频率 | `bash /root/workspace/camera/scripts/run_blur_forward_test.sh monitor` |
| 底盘 | `/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_chassis.sh` |
| IMU 转 90° | `bash /root/workspace/camera/scripts/test_imu_turn_90.sh` |
| **完整验收** | `bash /root/workspace/camera/scripts/run_blur_forward_test.sh forward` |
| 停止底盘 | `/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/stop_car.sh` |

> **注意**：含 `rclpy` 的脚本须通过 `.sh` 启动（自动 `source` TROS/ROS），勿直接 `python3`（会报 `No module named 'rclpy'`）。

---

## 七、关键配置说明（`config/blur_calib.yaml`）

### 停车（离焦）

| 参数 | 当前值 | 含义 |
|------|--------|------|
| `trigger.mode` | `s_blur_only` | 仅用 S_blur，不用 U（运动时 U 易误报） |
| `trigger.s_blur_stop` | `45.0` | 低于此停车（15 cm 标定≈30） |
| `trigger.min_cruise_frames` | `4` | 至少前进 4 帧后才允许触发 |
| `motion.linear_x` | `0.03` | 前进线速度 m/s |

### 转弯（IMU）

| 参数 | 当前值 | 含义 |
|------|--------|------|
| `motion.turn_mode` | `imu_yaw` | 四元数 yaw 闭环（推荐） |
| `motion.turn_deg` | `90.0` | 左转 90°（负值=右转） |
| `motion.turn_tolerance_deg` | `0.8` | 允许误差 ±0.8° |
| `motion.turn_coast_deg` | `3.3` | 提前停转补偿惯性 |
| `motion.angular_z` | `0.22` | 最大角速度 rad/s |

### 微调口诀

| 现象 | 调整 |
|------|------|
| 停车太早（>20 cm） | **提高** `s_blur_stop`（如 55） |
| 停车太晚（撞物） | **降低** `s_blur_stop`（如 35） |
| 转弯过冲（>91°） | **增大** `turn_coast_deg`（如 3.8） |
| 转弯不足（<89°） | **减小** `turn_coast_deg`（如 2.8） |

---

## 八、数据流

```text
[摄像头 v4l2 ~1.8Hz] → S_blur → 低于 45? → /cmd_vel 停车
                                              ↓
[/imu 四元数 yaw]  → IMU 闭环 → /cmd_vel 转 90° → 完成

底盘: run_chassis.sh → /imu, /odom, 执行 /cmd_vel
（本阶段不用 /scan、EKF、SLAM）
```

---

## 九、故障排查

| 现象 | 处理 |
|------|------|
| `set:: invalid option name` | 脚本 CRLF 问题，已修复；若复发：`sed -i 's/\r$//' 脚本.sh` |
| 采帧超时 | `pkill -9 ffmpeg`；拔插 USB 等 5 s；勿用 2560×1440 |
| `No module named rclpy` | 用 `test_imu_turn_90.sh` / `run_blur_forward_test.sh`，勿裸跑 python3 |
| 过早停车（30 cm） | 确认 `trigger.mode=s_blur_only`；勿开 `use_relative_trigger` |
| 转弯不准 | 先单独跑 `test_imu_turn_90.sh`；调 `turn_coast_deg` |
| `/dev/video0` busy | `fuser -k /dev/video0`；确保无其他程序占摄像头 |

---

## 十、与建图工程的关系

| 工程 | 用途 |
|------|------|
| `camera/` | **本阶段** 视觉离焦避障 |
| `RDK_X5_WHEELTEC_Motor_Test/` | 底盘驱动 + 建图终端命令 |
| `workplace_qing/` | 参考建图栈；IMU Mahony 修复见 `docs/MODIFICATIONS.md` |
| `ydlidar_ws/` | 雷达 SLAM（**第二阶段**再融合） |

---

## 十一、第二阶段预告（尚未实施）

- 视觉 + 雷达融合避障  
- YOLO 检测置信度参与 U 值  
- 自主探索 / 建图联调  

**当前第一阶段已验收完成，可在此文档基础上归档。**
