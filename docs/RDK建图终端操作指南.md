# RDK 建图终端操作指南

适用：RDK X5 + Wheeltec C30D + YDLIDAR X3，RViz 在 VM 上查看。

> **纯 2D 激光雷达建图**，不使用相机/深度相机；RViz 仅显示占用栅格地图、LaserScan 与 TF。  
> **建图栈（对齐 workplace_qing）**：T1 → **T1b 官方 EKF** → T2 → T3。EKF 订阅 `/imu`（**不用** `/imu_mapped` / `imu_yaw_mapper`）。  
> **朝向标定**：`mini_4wd_robot.urdf` 的 `laser_joint` / `gyro_joint`（**不用** `IMU_YAW_OFFSET`）。  
> **Mahony 根因**：`SAMPLING_FREQ=20` + 真实 `dt`（驱动已修复，无需 scale 补丁）。  
> **雷达**：`X3_rdk.yaml` → `reversion: false`；180° 由 URDF `laser_joint` roll π 承担。

---

## 零、上电前检查

1. 底盘 USB → `/dev/ttyACM0`，雷达 USB → `/dev/ttyUSB0`
2. 电池 ≥ 11V；OLED 显示 4WD，使能 ON
3. 断电重上电后 **10 秒内别碰车**（IMU 零点校准）
4. 确认雷达在转

```bash
export ROS_DOMAIN_ID=0
source /opt/tros/humble/setup.bash   # 若无 tros: source /opt/ros/humble/setup.bash
source /root/workspace/RDK_X5_WHEELTEC_Motor_Test/ros2_ws/install/setup.bash
source /root/workspace/ydlidar_ws/install/setup.bash
```

---

## 一、标准建图流程（RDK 多终端）


| 顺序  | 终端  | 命令                            | 说明                             |
| --- | --- | ----------------------------- | ------------------------------ |
| 0   | A   | `start_mapping_official.sh`   | 可选：清旧进程、等 USB、打印步骤             |
| 1   | B   | `run_chassis.sh --no-tf`      | T1 底盘 + URDF 静态 TF（laser/gyro） |
| 2   | C   | `run_odom_fusion_official.sh` | T1b 官方 EKF（`/odom` + `/imu`）   |
| 3   | D   | `run_ydlidar_sdk.sh`          | T2 雷达                          |
| 4   | —   | 面壁验收（见 §2.1）                  | T1b 启动后等 5 s，**车对墙停稳**         |
| 5   | E   | `run_slam_on_car.sh`          | T3 SLAM                        |
| 6   | F   | `run_teleop_calibrated.sh`    | RDK 遥控扫图                       |
| 7   | G   | VM RViz                       | Fixed Frame=`map`（见 §三）        |
| 8   | —   | `save_map_official.sh`        | 存图                             |


**数据流：**

```text
T1(/odom, /imu) → T1b EKF(/odom_combined + TF) → T2(/scan) → T3(/map)
静态 TF: robot_state_publisher + mini_4wd_robot.urdf
```

**各终端命令（可直接复制）：**

```bash
# [终端 B] T1
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_chassis.sh --no-tf

# [终端 C] T1b — 等 T1 起来后再开
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_odom_fusion_official.sh

# [终端 D] T2
/root/workspace/ydlidar_ws/scripts/run_ydlidar_sdk.sh

# [终端 E] T3 — T1b 稳定 5 s 且面壁验收 PASS 后再开
/root/workspace/ydlidar_ws/scripts/run_slam_on_car.sh

# [终端 F] 遥控
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_teleop_calibrated.sh
```

> **勿再使用**：`run_imu_yaw_mapper.sh`、`run_odom_fusion_mapped.sh`、`run_static_tf_laser.sh`（已废弃）。

---

## 二、扫图前验收（RDK）

### 2.1 面壁标定（最重要 — 判 scan 几何是否正确）

**目的**：`/scan` 红点与真实墙对齐 → URDF `laser_joint` 正确。  
**操作**：车**正对一面墙**（约 1～2 m），停稳。

**RViz（VM 或 RDK）**：


| 项           | 值                                         |
| ----------- | ----------------------------------------- |
| Fixed Frame | `base_footprint`（标定轴时用此帧，不是 `map`）        |
| LaserScan   | Topic=`/scan`，Reliability=**Best Effort** |


**通过标准**：红点落在正前方墙上，不在侧面或身后。

**RDK 自动化：**

```bash
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/verify_wall_scan_alignment.sh
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/verify_default_orientation.sh
ros2 run tf2_ros tf2_echo base_footprint laser
# laser 相对 base 的 yaw 来自 URDF（约 -51° + roll 180°），不是 0°
```

**若 FAIL**：改 URDF，不要调 `IMU_YAW_OFFSET`：

```bash
# 编辑 laser_joint 的 rpy（yaw 微调 ±几度）
# 文件: ros2_ws/src/wheeltec_c30d_driver/urdf/mini_4wd_robot.urdf
cd /root/workspace/RDK_X5_WHEELTEC_Motor_Test/ros2_ws
colcon build --packages-select wheeltec_c30d_driver
# 重启 T1 + T1b
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/restart_mapped_orientation.sh
```

### 2.2 转向与 EKF（停稳 / 转 90°）

```bash
# 停稳时 odom→base yaw ≈ 0°
ros2 run tf2_ros tf2_echo odom_combined base_footprint

# CCW 转 90°：/imu 与 /odom_combined 累计 yaw ≈ +90°（无需 scale 补丁）
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/echo_yaw_dual.sh --zero --with-tf
```

### 2.3 改 URDF / 重启 EKF 后

```bash
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/restart_mapped_orientation.sh
# 重扫 map（旧 map 朝向可能已错）:
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/prepare_fresh_map_scan.sh
```

---

## 三、VM 可视化

RDK 跑建图栈 + 遥控；**VM 只看地图**（也可 VM 键盘遥控，见 §3.4）。

**前提**：VM 与 RDK 同一网络（VMware **桥接**）；两边 `ROS_DOMAIN_ID=0`。

### 3.1 正确启动顺序（避免 Map Resolution=0）

1. **RDK**：T1 → T1b → 等 **5 s** → T2 → **面壁验收 PASS** → T3
2. **RDK**：慢走 1～2 m 或遥控一点 → `verify_rdk_map_publishing.sh` PASS
3. **VM**：`verify_vm_rviz_map.sh` PASS
4. **VM**：再开 RViz

### 3.2 VM 环境

```bash
export ROS_DOMAIN_ID=0
source /opt/ros/humble/setup.bash
# 若已配置 workplace_qing 风格 CycloneDDS peer，按 VM 文档 source 对应 env
```

**连通检查：**

```bash
ros2 topic list | grep -E 'scan|odom|map|tf'
ros2 topic hz /scan
bash ~/vm_mapping/scripts/verify_vm_rviz_map.sh
```

应能看到 `/scan`、`/map`、`/odom_combined` 等。

**RDK 端确认地图发布：**

```bash
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/verify_rdk_map_publishing.sh
```

### 3.3 打开 RViz

**方式 A — 已拷贝配置（推荐）：**

```bash
ros2 run rviz2 rviz2 -d ~/Desktop/rdk_x5_slam_vm.rviz
# 或: ros2 run rviz2 rviz2 -d ~/vm_mapping/config/rdk_x5_slam_vm.rviz
```

**方式 B — 共享工作区：**

```bash
ros2 run rviz2 rviz2 -d /root/workspace/ydlidar_ws/config/rdk_x5_slam_vm.rviz
```

**首次拷贝配置（RDK → VM）：**

```bash
scp /root/workspace/ydlidar_ws/config/rdk_x5_slam_vm.rviz skld@VM_IP:~/Desktop/
```

### 3.4 RViz 必设与目视标准


| 项               | 设置                      | 说明                        |
| --------------- | ----------------------- | ------------------------- |
| **Fixed Frame** | `map`（建图）               | 看黑点与红点是否重合                |
| Fixed Frame     | `base_footprint`        | **仅面壁标定**时用（§2.1）         |
| Fixed Frame     | `odom_combined`         | 查 TF 是否平滑                 |
| LaserScan       | `/scan`，**Best Effort** | 与驱动 QoS 一致                |
| Map             | `/map`                  | 灰底 + 黑点                   |
| MapMarkers      | 优先看此层                   | Map 若 Warn 仍可用 MapMarkers |


**建图目视通过标准（Fixed Frame=**`map`**）：**


| 检查        | 操作          | 通过                    |
| --------- | ----------- | --------------------- |
| **红点压黑墙** | 慢走沿墙        | LaserScan 与已建栅格重合     |
| **转弯无重影** | 慢速转 90°     | 墙线不重叠、无灰穿黑            |
| **地图朝向**  | 对照物理房间      | 不需脑补 180° 翻转          |
| TF 轴      | 不旋转 RViz 视图 | base/laser 与 map 一致运动 |


> 「RViz 相机」= View Controller，**不要用旋转视图来“修”朝向**。朝向错 → 改 URDF，不是转视图。

### 3.5 VM 备选遥控

RDK 额外开 smoother：

```bash
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_cmd_vel_smoother.sh
```

VM：

```bash
bash ~/vm_mapping/scripts/run_teleop_vm_keyboard.sh
```

---

## 四、扫图技巧


| 操作         | 说明                    |
| ---------- | --------------------- |
| **慢走**     | 优先边走边转，少原地猛转          |
| **按住 j/l** | 转弯持续按住，勿连点松键          |
| **弧线转弯**   | 大角度用 `u` / `o` 边走边转   |
| **转角前停**   | 到墙角先 `k`，再转           |
| **外轮廓先走**  | 沿墙慢走一圈，再补内部           |
| **线速度**    | 默认约 0.08 m/s（profile） |


锁存慢扫备选：`run_teleop_mapping.sh`

---

## 五、故障表


| 现象                         | 处理                                                                                          |
| -------------------------- | ------------------------------------------------------------------------------------------- |
| **转弯重影 / 灰穿黑**             | 先跑 `verify_wall_scan_alignment.sh`；微调 URDF `laser_joint` yaw；`prepare_fresh_map_scan.sh` 重扫 |
| **红点与墙不对齐**                | 改 URDF `laser_joint` rpy，**勿**用 `IMU_YAW_OFFSET` 或 `LASER_YAW`                              |
| **地图需脑补 180° 翻转**          | 确认 `reversion: false`；URDF `laser_joint` roll=π；勿 reversion+URDF 叠加                         |
| **转 90° 只显示 ~40°**         | 确认已 colcon build 新驱动（Mahony dt=20）；勿开 imu_yaw_mapper                                        |
| **T3 报 T1b 未运行**           | `run_odom_fusion_official.sh`                                                               |
| **T3 报 imu_yaw_mapper 在跑** | `restart_mapped_orientation.sh`（会 kill 旧 mapper）                                            |
| **map 不存在**                | T3 未跑 → `run_slam_on_car.sh`                                                                |
| **VM 看不到话题**               | `ROS_DOMAIN_ID=0`；桥接网络；RDK T2/T3 已起                                                         |
| **RViz 无 LaserScan**       | Reliability=Best Effort                                                                     |
| **Map Resolution=0**       | T3 未建图或 VM 未收到 `/map`；先让车动一点                                                                |
| **TF extrapolation**       | VM/RDK 时间不同步；重启栈                                                                            |


---

## 六、验收标准


| 检查                              | 标准                                             |
| ------------------------------- | ---------------------------------------------- |
| `verify_wall_scan_alignment.sh` | PASS：scan 点在车头前方                               |
| `verify_default_orientation.sh` | `/imu` 有数据；停稳 `odom→base` yaw ≈ 0°             |
| 转 90°                           | `/imu`、`/odom_combined` yaw ≈ ±90°（无 scale 补丁） |
| `verify_rdk_map_publishing.sh`  | RDK 发 `/map`                                   |
| `verify_vm_rviz_map.sh`         | VM 能收 `/map`、`/scan`                           |
| RViz Fixed Frame=`map`          | 红点压黑墙；慢转弯无重影；地图不需 180° 翻转                      |


---

## 七、最终验收（建图 + 自主避障 + VM RViz）

在标准建图流程基础上，用 **双目标视觉巡航** 代替遥控扫图：小车自主前进，遇 bottle / 纸盒自动绕障，同时 SLAM 建图，VM RViz 实时显示地图与激光。

### 7.1 一键打印步骤（RDK）

```bash
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/start_final_acceptance.sh
```

会执行 `stop_car` → 等 USB → preflight，并打印全部终端命令。

### 7.2 终端分工


| 顺序  | 终端  | 命令                                     | 说明                     |
| --- | --- | -------------------------------------- | ---------------------- |
| 0   | A   | `start_final_acceptance.sh`            | 可选入口                   |
| 1   | B   | `run_chassis.sh --no-tf`               | T1 底盘 + IMU            |
| 2   | C   | `run_odom_fusion_official.sh`          | T1b EKF                |
| 3   | D   | `run_ydlidar_sdk.sh`                   | T2 雷达（绕障需 `/scan`）     |
| 4   | —   | 面壁验收 §2.1                              | 可选；首次或改 URDF 后建议做      |
| 5   | E   | `run_slam_on_car.sh`                   | T3 SLAM                |
| 6   | F   | `run_vision_behavior_test.sh run-dual` | **T5 自主避障**（勿开 teleop） |
| 7   | G   | VM RViz                                | §三                     |
| 8   | —   | `verify_final_acceptance.sh`           | RDK 栈检查                |
| 9   | —   | `save_map_official.sh`                 | 验收通过后存图                |


**数据流（建图 + 避障）：**

```text
T1(/imu,/odom) → T1b(/odom_combined) → T2(/scan) → T3(/map)
                                              ↘
T5 视觉(run-dual): 相机 YOLO + ref → /cmd_vel → 绕障
VM RViz: /map + /scan + TF
```

### 7.3 RDK 各终端命令

```bash
# [B] T1
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_chassis.sh --no-tf

# [C] T1b — T1 起来后再开，停稳 5 s
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_odom_fusion_official.sh

# [D] T2
/root/workspace/ydlidar_ws/scripts/run_ydlidar_sdk.sh

# [E] T3 — T1b 稳定后再开
/root/workspace/ydlidar_ws/scripts/run_slam_on_car.sh

# [F] T5 双目标自主避障（bottle 转圈复检 + 纸盒直接绕障）
bash /root/workspace/camera/scripts/run_vision_behavior_test.sh run-dual
```

**禁止同时运行：**

- `run_teleop_calibrated.sh` 与 `run-dual`（二者都发 `/cmd_vel`）
- 已废弃的 `imu_yaw_mapper`

### 7.4 验收检查

**RDK（T4+T5 运行、小车慢走 1～2 m 后）：**

```bash
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/verify_final_acceptance.sh
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/verify_rdk_map_publishing.sh
```

**VM（ROS_DOMAIN_ID=0，与 RDK 同网段）：**

```bash
export ROS_DOMAIN_ID=0
source /opt/ros/humble/setup.bash
bash ~/vm_mapping/scripts/verify_vm_rviz_map.sh
ros2 run rviz2 rviz2 -d ~/vm_mapping/config/rdk_x5_slam_vm.rviz
```

### 7.5 通过标准


| 项目     | 标准                                                    |
| ------ | ----------------------------------------------------- |
| SLAM   | `/map` 随小车移动扩大；无 queue full / TF extrapolation        |
| RViz   | Fixed Frame=`map`；红点压黑墙；LaserScan=`/scan` Best Effort |
| Bottle | 识别 → IMU 转圈复检 → 矩形绕障 → 恢复巡航                           |
| 纸盒     | YOLO + zone + ref 确认 → 矩形绕障 → 恢复巡航                    |
| 监控     | `ros2 topic echo /vision_behavior/state --once` 随阶段变化 |


**场地准备：** 在巡航路径上放置 bottle 与纸盒，保持 0.5～2 m 可见距离；首次可 `--dry-run` 测相机：

```bash
bash /root/workspace/camera/scripts/run_vision_behavior_test.sh dry
```

### 7.6 存图与停止

```bash
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/save_map_official.sh final_acceptance_$(date +%Y%m%d)
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/stop_car.sh
```

---

## 附录：最简命令手册

```bash
# === 0 入口（可选）===
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/start_mapping_official.sh
# 最终验收（建图+自主避障）见 §七：
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/start_final_acceptance.sh

# === 1 建图栈（各开一终端）===
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_chassis.sh --no-tf
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_odom_fusion_official.sh
/root/workspace/ydlidar_ws/scripts/run_ydlidar_sdk.sh

# === 2 扫图前（车对墙停稳）===
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/verify_wall_scan_alignment.sh
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/verify_default_orientation.sh
ros2 run tf2_ros tf2_echo odom_combined base_footprint

# === 3 T3 + 扫图驱动 ===
/root/workspace/ydlidar_ws/scripts/run_slam_on_car.sh
# 遥控扫图：
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_teleop_calibrated.sh
# 最终验收 — 自主避障扫图（勿与 teleop 同开）：
bash /root/workspace/camera/scripts/run_vision_behavior_test.sh run-dual
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/verify_final_acceptance.sh

# === 4 VM 可视化 ===
export ROS_DOMAIN_ID=0 && source /opt/ros/humble/setup.bash
bash ~/vm_mapping/scripts/verify_vm_rviz_map.sh
ros2 run rviz2 rviz2 -d ~/vm_mapping/config/rdk_x5_slam_vm.rviz
# Fixed Frame=map；面壁标定改用 base_footprint

# === 5 改 URDF 后 ===
# colcon build --packages-select wheeltec_c30d_driver
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/restart_mapped_orientation.sh
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/prepare_fresh_map_scan.sh

# === 6 存图 / 停止 ===
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/save_map_official.sh my_room
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/stop_car.sh

bash /root/workspace/camera/scripts/run_trash_bottle_spin_test.sh run

图片现在保存到 Cursor 可直接打开的路径：
bash /root/workspace/camera/scripts/run_vision_behavior_test.sh detect-tros

验证
1. 原厂检测（应看到 suitcase 绿框）：

bash /root/workspace/camera/scripts/run_vision_behavior_test.sh detect-tros


2. 仅测纸盒绕障：

# 终端1 底盘  终端2 雷达  终端3：
bash /root/workspace/camera/scripts/run_vision_behavior_test.sh run-obstacle
3. 完整流程（bottle + 纸盒）：

bash /root/workspace/camera/scripts/run_vision_behavior_test.sh run

纸盒
bash /root/workspace/camera/scripts/run_vision_behavior_test.sh run-obstacle

拍摄bottle
bash /root/workspace/camera/scripts/run_vision_behavior_test.sh capture-ref-bottle

bottle

fuser -k /dev/video0 2>/dev/null; pkill -f 'dnn_node_example.*trash_bottle' 2>/dev/null; sleep 1

bash /root/workspace/camera/scripts/run_vision_behavior_test.sh run-bottle

/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_chassis.sh

联调
bash /root/workspace/camera/scripts/run_vision_behavior_test.sh run-dual
```

---

## 附录二：自主避障 + SLAM 建图 + VM RViz（终端速查）

> 详细说明见 **§七**；一键打印步骤：`start_final_acceptance.sh`  
> **禁止** `run-dual` 与 `run_teleop_calibrated.sh` 同开（都发 `/cmd_vel`）

### 数据流（一句话）

```text
T1(/imu,/odom) → T1b(/odom_combined) → T2(/scan) → T3(/map)
                                              ↘
T5 run-dual: 相机 YOLO → /cmd_vel 绕障（bottle 转圈复检 / 纸盒直接绕障）
VM RViz: 订阅 /map + /scan（ROS_DOMAIN_ID=0）
```

### RDK 终端（B～F，各开一个）

```bash
# [0 可选] 清进程 + 打印全文步骤
#  /root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/start_final_acceptance.sh

# [B] T1 底盘 + IMU（建图须 --no-tf，EKF 才发 odom_combined TF）
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_chassis.sh --no-tf

# [C] T1b 官方 EKF：/odom + /imu → /odom_combined
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_odom_fusion_official.sh

# [D] T2 雷达 → /scan（绕障 + SLAM 都需要）
/root/workspace/ydlidar_ws/scripts/run_ydlidar_sdk.sh

# [E] T3 SLAM → /map（T1b 停稳 5 s 后再开）
/root/workspace/ydlidar_ws/scripts/run_slam_on_car.sh

# [F] T5 双目标自主避障（bottle + 纸盒，替代遥控扫图）
bash /root/workspace/camera/scripts/run_vision_behavior_test.sh run-dual
# 配置：camera/dual_vision/dual_behaviors.yaml
# 视觉：camera/scripts/dual_vision_node.py
# 绕障：camera/scripts/rect_detour_node.py（bottle / 纸盒各一节点池）
```

### RDK 验收（小车慢走 1～2 m 后）

```bash
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/verify_final_acceptance.sh   # 栈 + 视觉 topic
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/verify_rdk_map_publishing.sh # /map 是否在发
```

### VM 终端（G，与 RDK 同网段）

```bash
export ROS_DOMAIN_ID=0
source /opt/ros/humble/setup.bash
bash ~/vm_mapping/scripts/verify_vm_rviz_map.sh          # 先验 /map /scan 能收到
ros2 run rviz2 rviz2 -d ~/vm_mapping/config/rdk_x5_slam_vm.rviz


# 或 scp：ydlidar_ws/config/rdk_x5_slam_vm.rviz → VM Desktop
# 必设：Fixed Frame=map；LaserScan=/scan（Best Effort）
```

### 通过标准（目视）


| 项目     | 看什么                      |
| ------ | ------------------------ |
| SLAM   | 地图黑点随小车移动扩大              |
| RViz   | 红点压黑墙，Fixed Frame=`map`  |
| Bottle | 识别 → 360° 复检 → 绕障 → 恢复巡航 |
| 纸盒     | YOLO/参考图确认 → 绕障 → 恢复巡航   |


### 存图 / 停止

```bash
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/save_map_official.sh final_acceptance_$(date +%Y%m%d)
/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/stop_car.sh
```

### 关键代码路径（备查）


| 模块          | 路径                                                             |
| ----------- | -------------------------------------------------------------- |
| 建图入口 / 验收脚本 | `RDK_X5_WHEELTEC_Motor_Test/scripts/start_final_acceptance.sh` |
| SLAM 实车     | `ydlidar_ws/scripts/run_slam_on_car.sh`                        |
| 双目标视觉入口     | `camera/scripts/run_vision_behavior_test.sh run-dual`          |
| 双目标主控       | `camera/scripts/dual_vision_node.py`                           |
| 判定逻辑        | `camera/dual_vision/cruise_judge.py`                           |
| 绕障状态机       | `camera/scripts/rect_detour_node.py`                           |
| bottle 绕障参数 | `camera/dual_vision/bottle/config/rect_detour_bottle.yaml`     |
| 纸盒绕障参数      | `camera/config/rect_detour_obstacle.yaml`                      |
| VM RViz 配置  | `ydlidar_ws/config/rdk_x5_slam_vm.rviz`                        |


