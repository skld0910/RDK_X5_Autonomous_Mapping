# bottle 参考图库（待采集）

与 `output/obstacle_ref_library/` 结构相同，供后续 **YOLO 未命中时的相似度兜底** 使用。

## 命名规范

- 文件名：`ref_001.jpg`、`ref_002.jpg` …（与纸盒库一致）
- 可选备注：`ref_021_left30.jpg`（采集脚本 `--note` 或交互 `note:xxx`）

## 采集建议

1. 小车停在 **bottle 触发位**（正前方、有色饮料瓶、与标定图类似距离）
2. 多角度/略变距离各拍一张：正前方、略左/右、略远/略近
3. 每张图内 bottle 尽量居中、清晰（避免严重失焦）
4. 目标 **15~25 张**，与纸盒库规模相当

## 采集命令

```bash
# 先 Ctrl+C 停掉 run / run-obstacle / run-bottle
bash /root/workspace/camera/scripts/run_vision_behavior_test.sh capture-ref-bottle
# 或单张
bash /root/workspace/camera/scripts/run_vision_behavior_test.sh capture-ref-bottle-once
```

## 配置（已预留，默认关闭）

`config/yolo_trash_bottle.yaml` → `ref_match.enabled: false`  
采够图、实车验证阈值后，改为 `enabled: true` 并调整 `min_similarity`。

## 目录状态

采集前为空；执行 `capture-ref-bottle` 后自动生成 `ref_*.jpg`。
