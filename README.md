# AprilTag 定位与倒车入库

## 运行

在 Jetson 图形桌面的终端中运行：

```bash
cd ~/AprilTag

# 只看相机和地图
./scripts/localization/run_localization.sh

# 泊车预览：显示控制指令，不连接 ROS，不驱动车辆
./scripts/parking/run_parking.sh

# 实际倒车入库：会驱动车辆
./scripts/parking/run_parking.sh --run
```

先退出其他车辆控制程序。首次将车放在目标前方（地图 +X 一侧），建议距目标 0.5–1 m、车头大致朝 +X；默认最大起始距离 3 m。墙体禁行区为 X [-0.5, 0] m、Y [-1.5, -0.5] m，路线必须避开，车辆坐标原点为车身几何中心。实际运行前准备人工接管；Ctrl+C、窗口中的 q 或 Esc 可停止。

两个窗口分别显示 D435i 画面和二维地图，保留相机 XYZ/角度及车辆 XY/Yaw。RGB 为 1280×720、30 FPS。SSH 无图形桌面时可加 `--headless`；不要同时启动多个相机程序。

## 倒车逻辑

首次 RGB 图像到达附近开始等待 3 秒，再等待 5 帧连续一致的视觉位姿。先沿 Y 倒车到目标 Y，再原地转向约 90°，沿 X 倒车到目标 X，最后原地修正到 Yaw=0°；接近每段目标时减速。转向后沿 X 倒车时持续修正 Y 和航向，不再以中途 Y 偏差中止；若越过目标 X 仍未进入 0.05 m 的目标范围，停车并提示未入位。墙体仅用于显示，不参与泊车中止。

看到 Tag 时用视觉校正位置；短时丢失时，对实际发布的线速度、角速度做圆弧积分，不使用 IMU 或轮速。推算会累积误差。重新识别到 Tag 后立即以 Tag 位姿重置推算位置。

- `TAG`：视觉定位，地图车身绿色。
- `DEAD_RECKONING` / `TAG_REJECTED`：指令里程推算，车身橙色。
- `DONE`：视觉位姿满足目标容差并保持 0.5 秒。
- `PREDICTED_STOP`：仅推算满足容差，已停车，尚未视觉确认；检查后重新运行。
- `ABORTED`：推算超限、运行超时或位姿异常，停车后需重新运行。

实际执行结束后保留状态约 2 秒，再退出并清理本次启动的驱动。首次运动指令后，控制更新超过 0.35 秒未到达则发送零速度；启动等待期间保持零速度。车辆状态失联或程序退出时也发送零速度。推算模式仍依赖相机进程正常供帧；相机卡住时停车。预览不发布指令，因此不会积分“建议指令”，也无法推算手推或其他控制器造成的运动。

### 泊车参数

统一在 `config/parking.yaml` 修改：

| 参数 | 当前值 |
|---|---|
| 目标 X、Y、Yaw | -0.5 m、0 m、0° |
| 车长、车宽 | 0.64 m、0.57 m |
| 到位容差 | 距离 < 0.05 m，航向误差 < 5° |
| 最大倒车速度 | 0.10 m/s |
| 最大角速度 | 0.15 rad/s |
| 连续推算上限 | 8 s、2.0 m、累计转动 180°，任一超限停车 |
| 单次运行超时 | 120 s |

`--run` 复用已有 ROS 1 Scout 驱动，会加载 `~/catkin_ws/devel/setup.bash`；定位采集仍使用 librealsense，不使用 ROS 相机驱动。不带 `--run` 不启动 ROS。已有 Scout 驱动或其他速度发布程序时，应先退出，避免重复控制。

车辆地图位姿使用最近 10 帧 X/Y/Yaw 中位数，再按 0.35 系数逐帧平滑；切换或丢失 Tag 时清空滤波历史。相机画面仍显示原始相机测量。\n\n## 地图和相机

地图原点为测量标签时车辆几何中心的位置，+X 为当时车头方向，+Y 向左，+Z 向上；停车目标为 (-0.5, 0, 0°)，车头朝 +X。两个 Tag 固定不动，共用地图坐标系。家族 tag36h11，黑框边长均为 0.096 m。

| ID | 中心 X | 中心 Y | 中心高度 | 标签正面朝向 | 图案顶部 |
|---|---|---|---|---|---|
| 0 | 0.46 m | -1.76 m | 0.38 m | +Y（Yaw 90°） | 向上 |
| 1 | 2.04 m | 0 m | 0.40 m | -X（Yaw 180°） | 向下 |

参数在 `config/parking_map.yaml`，角度单位为弧度。单个或两个 Tag 均可用于定位，其他 ID 只画框。先计算三维位姿，地图显示 XY/Yaw。地图车身轮廓使用实际长宽，紫色轮廓为目标，线条为车辆轨迹；灰色轮廓仅表示最后已知位置。

相机外参 `config/camera_mount.yaml`：位置 (0.08, 0.08, 0.39) m，Yaw/Pitch/Roll=(0°, -7.7°, +1.3°)，沿用此前采用值。

## 其他工具

```bash
# 键盘控制
./scripts/vehicle/start_keyboard.sh

# 实际前进：0.1 m/s，持续 1 秒
./scripts/vehicle/start_scout.sh

# 实际原地左转：理论 90°，0.3 rad/s，约 5.236 秒
./scripts/vehicle/run_turn_90.sh
# 反向
./scripts/vehicle/run_turn_90.sh --right

# 单标签独立测试：ID 0–9，每次只展示一个
./scripts/localization/run_localization.sh --single-tag

# 保留 ArUco ID 4 测试
./scripts/localization/run_localization.sh --family aruco
```

转向角来自指令积分，不是实际测量。安装外参对照使用 `--calibrate`；其 `config/vehicle_calibration.yaml` 仍为旧布局，更新后才能使用，不会自动覆盖正式外参。

## 程序关系

- `scripts/localization/run_localization.sh`：编译 `d435i_rgb.cpp`，启动 `bench_localize.py`；后者调用 `localization.py` 定位、`map_view.py` 绘图。
- `scripts/parking/run_parking.sh`：泊车入口，复用定位程序。`parking.py` 计算位姿推算和控制指令，`session.py` 连接视觉与控制，`scout_control.py` 仅在实际执行时通过 ROS 输出并监控停车。
- `scripts/vehicle/`：独立车辆工具及公共 Scout 启动脚本。
- `config/`：地图、相机、泊车参数；`docs/`：标签打印资料。

地图将墙显示为红色矩形；墙体不参与自动停车判断，运行前由现场人员确认路线。\n