# dual_vision — bottle + 纸盒双目标同等优先级

主目录 `camera/trash_bottle_yolo.py`、`scripts/vision_behavior_node.py` 等**不修改**；
本目录提供 bottle 独立副本 + 双目标判定/执行编排。

## 目录

| 路径 | 说明 |
|------|------|
| `bottle/trash_bottle_yolo.py` | bottle 检测（副本） |
| `bottle/trash_bottle_spin_node.py` | bottle 转圈状态机（副本，可单独调试） |
| `bottle/config/yolo_trash_bottle.yaml` | bottle 阈值 + 矩形触发区 |
| `bottle/config/rect_detour_bottle.yaml` | bottle 绕障（第1转 60° 等） |
| `cruise_judge.py` | **判定**：并行 peek bottle/纸盒，同等优先级 |
| `cruise_dispatch.py` | **执行**：串联父类 `_execute_bottle_trigger` / `_execute_obstacle_trigger` |
| `dual_behaviors.yaml` | 双目标 master 配置 |

## 运行

```bash
# 终端1 底盘 + 终端2 雷达（与 run 相同）
bash /root/workspace/camera/scripts/run_vision_behavior_test.sh run-dual
```

## 逻辑

1. 每帧 YOLO 一次 → `detect_frame` 得 bottle + 纸盒
2. `DualCruiseJudge.resolve_equal` 并行判定，**无 obstacle/bottle 固定先后**
3. 达标 → `DualCruiseDispatch` → 原有停/转圈/绕障流程（父类实现）

同帧双达标时按置信度决胜（现场不会同时放置两目标）。
