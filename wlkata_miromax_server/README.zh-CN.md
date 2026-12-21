# wlkata_miromax_server

语言：[English](README.md) | [中文](README.zh-CN.md) | [한국어](README.ko.md)

WLKATA MiroMax 机械臂的串口服务器。GUI、MoveIt 和自定义节点都与本节点通信，不各自打开串口。

真机模式依托官方 Python SDK **wlkatapython 1.0.0**。

不接真机，启动 GUI 和 RViz：

```bash
ros2 launch wlkata_miromax_server bringup_sim.launch.py
```

启动 GUI、RViz 和真机：

```bash
ros2 launch wlkata_miromax_server bringup_real.launch.py
```

需要指定串口时：

```bash
ros2 launch wlkata_miromax_server bringup_real.launch.py serial_port:=/dev/ttyACM0
```

请先安装套件依赖。安装命令、编译、硬件和接口说明见套件 [README](../README.zh-CN.md)。

## 许可证

版权归 WLKATA 所有。Apache License 2.0。见 [LICENSE](LICENSE)。许可证原文为英文，以英文文本为准。
