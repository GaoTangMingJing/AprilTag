# AprilTag 实时定位

使用 Jetson 上的 D435i RGB 相机，通过 librealsense 直接取图，使用 OpenCV 检测 tag36h11 并估计相机相对标签的位姿。程序不启动 ROS。

## 运行

将 10 cm 黑框边长的 tag36h11 ID 0 固定在相机前，连接 D435i，在 Jetson 桌面终端运行：

```bash
cd ~/AprilTag
./test/run_bench.sh
```

窗口会框出标签并显示相机相对 Tag 的位置和姿态。按 `q` 或 `Esc` 退出。首次运行会编译相机读取程序，需要已安装 librealsense2、OpenCV 和 AprilTag 所需 Python 包。

无图形界面时可运行：

```bash
./test/run_bench.sh --headless --frames 150
```

标签 ID、黑框实测边长及标签坐标在 `config/bench_tags.yaml`。改动尺寸时应测黑框外沿并以米填写。
