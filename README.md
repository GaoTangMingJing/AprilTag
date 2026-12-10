# AprilTag 实时定位

Jetson 上使用 librealsense 直接读取 D435i RGB 图像，OpenCV 检测 tag36h11 并计算相机相对标签的位姿。定位程序不启动 ROS。

## 运行定位

连接 D435i，在 Jetson 桌面终端运行：

```bash
cd ~/AprilTag
./scripts/run_localization.sh
```

窗口会框出识别到的标签并显示相机相对 Tag 的位置和姿态。按 `q` 或 `Esc` 退出。首次运行会编译 `scripts/d435i_rgb.cpp`。默认采集 640×480、30 FPS。无图形界面时可运行 `./scripts/run_localization.sh --headless --frames 150`。

标签 ID、黑框实测边长及标签坐标在 `config/bench_tags.yaml`。打印资料见 `docs/tag36h11 IDs 0-9.pdf`。

## 项目结构

- `scripts/`：相机采集、实时定位入口和位姿算法。
- `scripts/vehicle/`：车辆控制程序。
- `config/`：标签地图配置。
- `docs/`：标签打印资料。

运行车辆控制工具需要车载 ROS 1 环境；它们与本定位程序相互独立。

