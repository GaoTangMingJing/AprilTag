# AprilTag 定位

## 运行

在 Jetson 图形桌面的终端中运行（不使用 ROS）：

```bash
cd ~/AprilTag
./scripts/localization/run_localization.sh
```

打开两个窗口：相机画面框出 Tag，保留相机 XYZ、角度和车辆 XY、Yaw；二维地图显示标签、车辆位置点和车头箭头。按任一窗口中的 q 或 Esc 退出。

D435i RGB：1280×720、30 FPS。无桌面时仅打印：

```bash
./scripts/localization/run_localization.sh --headless --frames 150
```

## 地图坐标

原点为测量标签时车辆基准点的位置，+X 为当时车头方向，+Y 向左，+Z 向上。车辆仍在原位时，输出应接近 X=0、Y=0、Yaw=0°。停车目标采用该原点，目标位姿为 (0, 0, 0°)。

配置：`config/parking_map.yaml`。AprilTag 家族为 tag36h11。Tag 0 图案顶部朝上，Tag 1 顶部朝下（已配置平面内旋转 180°，不改变正面朝向）。

| ID | 黑框边长 | 中心 X | 中心 Y | 中心高度 Z | 正面朝向 |
|---|---|---|---|---|---|
| 0 | 0.096 m | 0.46 m | -1.76 m | 0.38 m | +Y，Yaw=90° |
| 1 | 0.096 m | 2.04 m | 0 m | 0.40 m | -X，Yaw=180° |

配置中的角度使用弧度。两标签共用一个坐标系，可分别或同时参与定位；其他 ID 只画框，不参与地图定位。三维求解后地图仅显示 XY、Yaw。高度按用户给定近似值，标签须固定不动。

网格间隔 0.5 m；箭头代表车头，不代表车身尺寸。标签丢失时提示定位无效，最后位置显示为灰色。车辆尺寸暂按长 0.64 m、宽 0.57 m；当前无障碍物配置，地图仍以位置点和箭头显示车辆，尚未接入自动泊车控制。

相机外参在 `config/camera_mount.yaml`：位置 (0.08, 0.08, 0.39) m，Yaw/Pitch/Roll=(0°, -7.7°, +1.3°)，沿用此前采用值，尚未完整验证精度。

## 其他模式

```bash
# 独立单标签测试，ID 0–9 各自作为原点；每次只展示一个
./scripts/localization/run_localization.sh --single-tag

# 保留 ArUco 6×6 ID 4 测试，不显示共享地图
./scripts/localization/run_localization.sh --family aruco

# 安装外参对照：首帧后等 3 秒，采集 30 个有效位姿
./scripts/localization/run_localization.sh --calibrate
```

标定模式仍读取 `config/vehicle_calibration.yaml` 中旧测量位置，当前两标签布局不能直接用于该命令；重新使用前必须更新标定配置。标定结果不自动覆盖外参。

## 车辆工具（ROS 1）

```bash
# 键盘控制
./scripts/vehicle/start_keyboard.sh

# 实际前进：0.1 m/s，持续 1 秒
./scripts/vehicle/start_scout.sh
```

### 原地转向 90° 测试

在板子终端运行（会实际驱动车辆；先退出键盘控制等速度发布程序）：

```bash
./scripts/vehicle/run_turn_90.sh
# 反方向测试：
./scripts/vehicle/run_turn_90.sh --right
```

默认左转，线速度 0，角速度 +0.3 rad/s，持续约 5.236 秒后发零速度；右转为 -0.3 rad/s。自动启动 ROS 1 Scout 驱动，测试结束清理；已有 Scout 驱动时拒绝重复启动。Ctrl+C 可提前停车。请准备人工接管。

不使用 Tag、IMU 或测量角度闭环。输出的累计角度来自速度指令积分，是理论值，实际是否达到 90° 由现场观察。打滑、启动与停车延迟均会导致误差。仅预览、不连接 ROS 或车辆：`python3 scripts/vehicle/turn_90.py`。

后续泊车采用无 IMU 的速度指令积分补偿 Tag 短时丢失；当前地图尚未接入该推算，丢失 Tag 时仍显示定位无效。

运行运动工具前确认周围安全，并准备人工接管。定位程序本身不会控制车辆。

## 程序关系

`run_localization.sh` 编译并启动 `d435i_rgb.cpp` 采集图像，交给 `bench_localize.py`；后者调用 `localization.py` 计算位姿，调用 `map_view.py` 绘制地图。以上程序均位于 `scripts/localization/`，只需执行启动脚本。

地图与外参位于 `config/`；打印资料位于 `docs/`；车辆控制工具独立位于 `scripts/vehicle/`。
