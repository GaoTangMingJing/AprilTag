# Scout Mini 前进测试

在车旁确认前方空间和遥控接管后，在 Jetson 上运行：

```bash
cd ~/AprilTag
./test/start_scout.sh
```

脚本加载 Noetic 和车载工作区，在需要时配置 CAN，然后启动底盘。若已有 Scout 底盘节点运行，脚本会提示先退出该节点。收到正常底盘反馈后，车辆以 0.1 m/s 前进 1 秒，随后收到零速度指令。脚本退出时会关闭它启动的底盘。

## 键盘遥控

在 Jetson 的交互式终端运行 
```bash
cd ~/AprilTag 
./test/start_keyboard.sh
```
脚本会使用已启动的 Scout 底盘，或启动底盘后进入键盘遥控。初始线速度为 0.3 m/s，转向角速度为 0.3 rad/s。按终端提示操作，`i` 前进，`,` 后退，`k` 停车，`Ctrl+C` 退出。停止按键超过 0.5 秒会发送零速度。
