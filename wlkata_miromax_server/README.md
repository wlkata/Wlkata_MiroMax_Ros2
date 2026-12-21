# wlkata_miromax_server

Language: [English](README.md) | [中文](README.zh-CN.md) | [한국어](README.ko.md)

Serial server for the WLKATA MiroMax arm. The GUI, MoveIt, and custom nodes talk to this node instead of opening the serial port themselves.

Real-robot mode depends on the official Python SDK **wlkatapython 1.0.0**.

GUI and RViz without the real arm:

```bash
ros2 launch wlkata_miromax_server bringup_sim.launch.py
```

GUI, RViz, and the real arm:

```bash
ros2 launch wlkata_miromax_server bringup_real.launch.py
```

Specify the serial port when needed:

```bash
ros2 launch wlkata_miromax_server bringup_real.launch.py serial_port:=/dev/ttyACM0
```

Install the suite dependencies first. See the suite [README](../README.md) for the install commands, build, hardware, and interface details.

## License

Copyright 2026 WLKATA. Apache License 2.0. See [LICENSE](LICENSE).
