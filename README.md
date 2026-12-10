# AprilTag 项目

## 实时定位（不使用 ROS）

Jetson 桌面终端连接 D435i 后运行：

```bash
cd ~/AprilTag
./scripts/localization/run_localization.sh
```

OpenCV 窗口会框出 Tag 并显示相机相对 Tag 的位姿。按 `q` 或 `Esc` 退出。默认 RGB 为 640×480、30 FPS。无桌面时可运行 `./scripts/localization/run_localization.sh --headless --frames 150`。

标签 ID、黑框边长和参考坐标在 `config/bench_tags.yaml`，尺寸单位为米。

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
