# RDK X5 自主建图与避障 — 整合工程

Wheeltec C30D + YDLIDAR X3 + RDK X5：SLAM 建图、双目标视觉自主避障（bottle + 纸盒）、VM RViz 可视化。

**工程根目录：** `/root/workspace/RDK_X5_Autonomous_Mapping`

> 本工程由 `camera/`、`RDK_X5_WHEELTEC_Motor_Test/`、`ydlidar_ws/` 运行时模块复制整合而成，路径自洽，可独立运行。

---

## 目录结构

```
RDK_X5_Autonomous_Mapping/
├── README.md                 # 本文件
├── config/
│   └── car_ports.env         # USB 串口映射
├── docs/
│   ├── RDK建图终端操作指南.md  # 完整操作手册
│   └── 代码导读.md             # 源码结构、状态机、topic 说明
├── maps/                     # 存图目录（save_map 默认写入）
├── scripts/                  # 整合入口（推荐从这里开始）
│   ├── env.sh                # 统一 ROS/TROS/Python 环境
│   ├── start_acceptance.sh   # 验收入口：停栈 + 预检 + 打印 T1~T5 步骤
│   ├── verify_acceptance.sh  # RDK 栈验收检查
│   ├── stop_all.sh           # 停止全部节点
│   └── pack_vm_client.sh     # 打包 VM RViz 客户端
├── vision/                   # 视觉避障模块
│   ├── scripts/              # run_vision_behavior_test.sh run-dual 等
│   ├── config/               # YOLO / 绕障 YAML
│   ├── dual_vision/          # 双目标 bottle + 纸盒
│   ├── output/               # 参考图库、标定输出
│   └── *.py                  # YOLO daemon、检测、绕障逻辑
├── chassis/                  # 底盘 + EKF 模块
│   ├── scripts/              # run_chassis.sh、EKF、teleop、存图
│   ├── config/               # EKF、IMU、运动参数
│   └── ros2_ws/              # wheeltec_c30d_driver 等
└── lidar/                    # 雷达 + SLAM 模块
    ├── scripts/              # run_ydlidar_sdk.sh、run_slam_on_car.sh
    ├── config/               # SLAM 参数、RViz 配置
    ├── src/                  # ydlidar_ros2_driver 源码
    └── install/              # 已编译驱动（可直接 source）
```

详细说明见 [`docs/代码导读.md`](docs/代码导读.md)（模块职责、状态机、topic 对照）。

---

## 快速开始（最终验收）

### 1. 一键打印全流程

```bash
bash /root/workspace/RDK_X5_Autonomous_Mapping/scripts/start_acceptance.sh
```

### 2. RDK 各终端（按序）

| 终端 | 命令 |
|------|------|
| T1 | `bash .../chassis/scripts/run_chassis.sh --no-tf` |
| T1b | `bash .../chassis/scripts/run_odom_fusion_official.sh` |
| T2 | `bash .../lidar/scripts/run_ydlidar_sdk.sh` |
| T3 | `bash .../lidar/scripts/run_slam_on_car.sh` |
| T5 | `bash .../vision/scripts/run_vision_behavior_test.sh run-dual` |

**勿同时运行** `run_teleop_calibrated.sh` 与 `run-dual`（争抢 `/cmd_vel`）。

### 3. VM RViz

```bash
# RDK 上打包
bash /root/workspace/RDK_X5_Autonomous_Mapping/scripts/pack_vm_client.sh

# VM 上解压后
export ROS_DOMAIN_ID=0
source /opt/ros/humble/setup.bash
bash ~/vm_mapping/scripts/verify_vm_rviz_map.sh
ros2 run rviz2 rviz2 -d ~/vm_mapping/config/rdk_x5_slam_vm.rviz
```

Fixed Frame=`map`，LaserScan=`/scan`（Best Effort），Map=`/map`。

### 4. 验收与存图

```bash
bash /root/workspace/RDK_X5_Autonomous_Mapping/scripts/verify_acceptance.sh
bash /root/workspace/RDK_X5_Autonomous_Mapping/chassis/scripts/save_map_official.sh final_acceptance_$(date +%Y%m%d)
bash /root/workspace/RDK_X5_Autonomous_Mapping/scripts/stop_all.sh
```

---

## 子模块说明

| 模块 | 功能 | 主入口 |
|------|------|--------|
| **vision** | YOLO 检测、bottle 转圈、纸盒/bottle 矩形绕障 | `run_vision_behavior_test.sh run-dual` |
| **chassis** | C30D 驱动、IMU、EKF 融合 | `run_chassis.sh --no-tf` |
| **lidar** | YDLIDAR X3、slam_toolbox 建图 | `run_ydlidar_sdk.sh` → `run_slam_on_car.sh` |

---

## 环境要求

- RDK X5：`/opt/tros/humble`（BPU YOLO）、udev 规则（`chassis/scripts/install_mapping_boot.sh`）
- VM：`/opt/ros/humble`，与 RDK 同网段、`ROS_DOMAIN_ID=0`
- 设备：`/dev/wheeltec_controller`、`/dev/ydlidar`、`/dev/video0`

---

## 与原始分散目录的关系

| 整合路径 | 原路径 |
|----------|--------|
| `vision/` | `/root/workspace/camera/` |
| `chassis/` | `/root/workspace/RDK_X5_WHEELTEC_Motor_Test/` |
| `lidar/` | `/root/workspace/ydlidar_ws/` |

原始目录仍保留，可并行使用；**新验收推荐只用本整合工程**。

离线标定（可选）：`/root/workspace/yolo_obstacle_training/`、`yolo_bottle_training/` 未纳入本包。

---

## YOLO 原厂框图（报告用）

```bash
bash /root/workspace/RDK_X5_Autonomous_Mapping/vision/scripts/run_vision_behavior_test.sh detect-boxed
```

框图：`vision/output/yolo_test_frames/detect_boxed_tros.jpeg`
