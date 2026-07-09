# 摄像头模块 — RDK X5 视觉避障

## 第一阶段（已完成）

**目标**：固定焦距摄像头 + 离焦模糊检测 → 15 cm 停车 → IMU 闭环转 90°（无雷达）

**操作手册**：[docs/PHASE1_视觉避障操作指南.md](docs/PHASE1_视觉避障操作指南.md)

**快速验收**：

```bash
# 终端 1
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_chassis.sh

# 终端 2
bash /root/workspace/camera/scripts/run_blur_forward_test.sh forward
```

## 第二阶段（代码已实现，待实车验收）

**目标**：直线巡航 → 雷达发现矩形障碍 → 折线贴边绕障 → 恢复 θ0 继续直行（**不用 Nav2**）

**方案文档**：[docs/PHASE2_矩形绕障状态机.md](docs/PHASE2_矩形绕障状态机.md)

**快速验收**：

```bash
# 终端 1
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_chassis.sh

# 终端 2
/root/workspace/ydlidar_ws/scripts/run_ydlidar_sdk.sh

# 终端 3 — 先扇区，再绕障
bash /root/workspace/camera/scripts/run_scan_geometry_test.sh
bash /root/workspace/camera/scripts/run_rect_detour_test.sh run
```

**传感器分工**：雷达主绕障 · IMU 转 90° · 摄像头紧急/感知辅助（P2-6 可选）

**纸盒 YOLO 映射与集成**：[docs/纸盒障碍物识别与绕障集成指南.md](docs/纸盒障碍物识别与绕障集成指南.md)

## 物品② bottle 捡垃圾（已实现，可独立测试）

**目标**：检测到 bottle（score≥0.55）→ IMU 原地转 360° → 复检 → 仍在则继续转圈，消失则前进

```bash
# 仅检测（离线）
bash /root/workspace/camera/scripts/run_trash_bottle_spin_test.sh detect

# 实车（终端1 先 run_chassis.sh）
bash /root/workspace/camera/scripts/run_trash_bottle_spin_test.sh run
```

## 目录结构

| 路径 | 说明 |
|------|------|
| `config/blur_calib.yaml` | Phase 1 标定与触发参数 |
| `config/yolo_obstacle.yaml` | 物品① 纸盒 COCO→纸盒映射与标定 |
| `config/yolo_trash_bottle.yaml` | 物品② bottle 阈值与转圈参数 |
| `yolo_bpu_daemon.py` | YOLO BPU 常驻推理（~0.02s/帧） |
| `trash_bottle_yolo.py` | 物品② bottle TROS 检测 |
| `scripts/trash_bottle_spin_node.py` | 物品② 转圈状态机节点 |
| `scripts/run_trash_bottle_spin_test.sh` | 物品② 独立测试入口 |
| `config/yolo_endpoint_person.yaml` | 物品③ 终点 person 阈值与位置裁决 |
| `obstacle_yolo.py` | 障碍物判定与重标注 API |
| `docs/纸盒障碍物识别与绕障集成指南.md` | 物品①②③ 映射、置信度、行为、握手信号 |
| `scan_geometry.py` | 雷达扇区测距 |
| `scripts/rect_detour_node.py` | Phase 2 绕障状态机 |
| `imu_turn.py` / `capture_util.py` | 核心逻辑 |
| `embodied_competition/` | 历史竞赛资料与参考代码 |
| `docs/` | 阶段文档 |

## 建图栈（独立）

2D 激光建图仍使用 `RDK_X5_WHEELTEC_Motor_Test` + `ydlidar_ws`，见 [RDK建图终端操作指南](../RDK_X5_WHEELTEC_Motor_Test/RDK建图终端操作指南.md)。

IMU 底层修复参考：`workplace_qing/docs/MODIFICATIONS.md`
