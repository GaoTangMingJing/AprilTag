# AprilTag 自主泊车

先用笔记本上的 D435i 验证 RGB 定位。上车阶段复用定位算法，接入 Jetson 已有的 ROS 1 Noetic。

## 笔记本运行

用 USB 3 连接 D435i，把 **tag36h11 ID 0** 竖直放在镜头前。配置已按黑框外沿 **10 cm** 设置。标签编号或黑框实测边长不同时，修改 [bench_tags.yaml](config/bench_tags.yaml)。

在笔记本桌面终端运行。程序使用已安装的 librealsense2 和 OpenCV，首次运行会在项目的 `build/` 中编译相机读取程序。

```bash
cd ~/Robotic/AprilTag
./run_bench.sh
```

画面显示检测框和相机位姿，`Q` 或 `Esc` 退出。无图形界面时，可采 150 帧并在终端查看统计量。

```bash
./run_bench.sh --headless --frames 150
```

## 怎么验证

- 让镜头与标签中心等高并尽量正对，分别量出到标签平面约 0.5 m 和 1.0 m 的垂直距离。比较输出的 `X` 和卷尺读数，留意静止时的波动。
- 桌面坐标原点在标签中心。+X 从标签朝向相机，+Z 向上，面对标签时 +Y 向右。标签图案要正贴，上下倒置会改变姿态读数。
- 横移或转动相机，观察位置和角度的变化。遮住标签时画面应显示 `NO VALID TAG POSE`，移开后应恢复。
