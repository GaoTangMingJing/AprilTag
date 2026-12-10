# AprilTag 项目

## 实时定位（不使用 ROS）

Jetson 桌面终端连接 D435i 后运行：

```bash
cd ~/AprilTag
./scripts/localization/run_localization.sh
```

OpenCV 窗口会框出 Tag 并显示车辆在当前标签参考坐标系中的 X、Y、Yaw。按 `q` 或 `Esc` 退出。默认 RGB 为 1280×720、30 FPS。无桌面时可运行 `./scripts/localization/run_localization.sh --headless --frames 150`。

普通模式支持 tag36h11 ID 0–9，ID 0 黑框实测边长为 9.6 cm，ID 1–9 暂按 10 cm（使用前实测修改）。每次只展示一个标签，输出车辆相对当前标签的位置和航向角；更换标签会切换坐标原点。同时看到多个已配置标签时暂停位姿计算。尺寸在 `config/bench_tags.yaml` 中修改，单位为米。

## 车辆控制工具（ROS 1）

键盘控制 Scout Mini：

```bash
cd ~/AprilTag
./scripts/vehicle/start_keyboard.sh
```

以 0.1 m/s 前进 1 秒：

```bash
cd ~/AprilTag
./scripts/vehicle/start_scout.sh
```

前进测试会驱动车辆。运行前确认前方安全并准备遥控接管。

## 文件说明

- `scripts/localization/run_localization.sh`：编译采集器并启动定位。
- `scripts/localization/d435i_rgb.cpp`：librealsense 相机采集器，由启动脚本调用。
- `scripts/localization/bench_localize.py`：OpenCV Tag 检测、画框和位姿显示，由启动脚本调用。
- `scripts/localization/localization.py`：位姿算法库，由定位程序调用。
- `scripts/vehicle/forward_01.py`：前进测试节点，由 `start_scout.sh` 调用。
- `docs/tag36h11 IDs 0-9.pdf`：Tag 打印资料。

## 相机安装标定

保持车、相机及 Tag 静止。Tag 中心位于车体坐标 `(1.76, -0.14, 0.15) m`，ID 0 黑框实测边长 9.6 cm，竖直且图案正对车辆、顶部朝上。

```bash
cd ~/AprilTag
./scripts/localization/run_localization.sh --calibrate
```

首帧到达后等待 3 秒，采集 30 个有效位姿，输出相机在车体坐标系的位置、Yaw/Pitch/Roll 角度和波动；按 `q` 取消。已知 Tag 位姿在 `config/vehicle_calibration.yaml`。车体系 X 向前、Y 向左、Z 向上。结果尚需核对后才能用作安装外参，不自动保存为正式标定。

## ArUco 图案识别

新图案为 ArUco 6×6 ID 4，黑框实测边长 20 cm。运行：

```bash
./scripts/localization/run_localization.sh --family aruco
```

画面会框出标签，输出车辆相对标签参考坐标系的位置和航向角。参数在 `config/aruco_tags.yaml`。默认不加 `--family` 时仍使用 AprilTag。

### ArUco ID 4 安装标定

保持车、相机和标签静止。ID 4 黑框边长 20 cm，中心在车体系 `(1.675, 0, 0.15) m`，板面竖直正对车头；配置已计入图案旋转（对应原始 Roll 约 +90° 补偿）。

```bash
./scripts/localization/run_localization.sh --family aruco --calibrate
```

收到首帧后等 3 秒，采集 30 个有效位姿，输出相机在车体坐标系的位置、角度和波动。参数在 `config/aruco_vehicle_calibration.yaml`，`in_plane` 为绕标签自身外法线的旋转角（弧度），通过完整坐标变换应用。实测相机位置约 `(0.08, 0.08, 0.39) m`，仅作为结果核对参考。

## 采用的相机安装外参

保存于 `config/camera_mount.yaml`：位置 XYZ 为 `(0.08, 0.08, 0.39) m`，Yaw/Pitch/Roll 为 `(0°, -7.7°, +1.3°)`。位置来自尺量，角度采用用户指定值。车体及相机前左上坐标约定下旋转为 `Rz(Yaw) Ry(Pitch) Rx(Roll)`；负 Pitch 表示朝上仰。

普通模式已加载该配置，输出车辆相对标签参考坐标系的位置和航向角；`--calibrate` 仍用于测量对照，不会覆盖此配置。

## 查看车辆位置

当前使用 ArUco ID 4：

```bash
./scripts/localization/run_localization.sh --family aruco
```

框选标签，先显示原相机 XYZ 和 Yaw/Pitch/Roll，再在下方显示 Vehicle X、Y（米）和 Vehicle Yaw（度）；终端同步输出两组数据。位置对应车体原点。参考原点在标签中心，+X 从标签正面朝外，+Z 竖直向上，+Y 由右手坐标系确定。车辆面向标签时 Yaw 接近 ±180°，不要求为 0°。当前 ID 4 的 90° 图案旋转已计入配置。标签丢失时显示无有效位姿；按 `q` 或 `Esc` 退出。
