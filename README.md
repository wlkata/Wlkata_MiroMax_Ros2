# wlkata_miromax

Language: [English](README.md) | [中文](README.zh-CN.md) | [한국어](README.ko.md)

ROS 2 Humble packages for the WLKATA MiroMax arm and electric parallel gripper.

The serial port is owned by one node, `wlkata_miromax_server`. The GUI, MoveIt, and custom nodes send commands through that server.

Real-robot communication depends on the official WLKATA Python SDK **wlkatapython 1.0.0**. These packages are written against that SDK version.

## Packages

| Package | Role |
|---------|------|
| `wlkata_miromax_description` | Arm URDF, meshes, and RViz display |
| `wlkata_miromax_parallel_gripper` | Electric parallel gripper URDF and meshes |
| `wlkata_miromax_interfaces` | `GoJoints` and `SetGripper` services |
| `wlkata_miromax_server` | Serial server, joint GUI, and real-robot launch files |

Keep these four packages together under one workspace folder, for example `~/ros2_ws/src/wlkata_miromax`.

## Requirements

Install these dependencies before building or launching the packages. ROS 2 Humble is assumed to be installed already.

| Dependency | Needed for |
|------------|------------|
| ROS 2 Humble | All packages |
| `ros-humble-rviz2` | RViz |
| `ros-humble-robot-state-publisher` | TF from `/joint_states` |
| `ros-humble-joint-state-publisher` | Description launch files |
| `ros-humble-joint-state-publisher-gui` | Visualization-only sliders |
| `ros-humble-xacro` | Description package |
| `ros-humble-launch` / `ros-humble-launch-ros` | Launch files |
| `ros-humble-control-msgs` / `ros-humble-trajectory-msgs` | MoveIt trajectory action |
| `python3-serial` | Serial support used by the SDK |
| `python3-tk` | **MiroMax Joint Control** GUI |
| `python3-colcon-common-extensions` | `colcon build` |
| `python3-rosdep` | Resolve `package.xml` dependencies |
| **wlkatapython 1.0.0** | Real-robot mode |

`wlkatapython` is not installed by `rosdep`. Real-robot mode needs the official SDK **1.0.0**. Simulation with `bringup_sim.launch.py` does not need the SDK or the serial port.

## Install dependencies

```bash
sudo apt update
sudo apt install -y \
  python3-pip \
  python3-serial \
  python3-tk \
  python3-colcon-common-extensions \
  python3-rosdep \
  ros-humble-rviz2 \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui \
  ros-humble-xacro \
  ros-humble-launch \
  ros-humble-launch-ros \
  ros-humble-ament-index-python \
  ros-humble-control-msgs \
  ros-humble-trajectory-msgs
```

Resolve the remaining ROS dependencies from `package.xml`:

```bash
sudo rosdep init
rosdep update
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/wlkata_miromax --ignore-src -r -y
```

Skip `sudo rosdep init` if it has already been run on this machine.

Give the current user access to the serial port, then log out and log back in:

```bash
sudo usermod -aG dialout $USER
```

Install the official SDK **wlkatapython 1.0.0** before using the real arm:

```bash
pip3 install -e /path/to/Wlkatapython-SDK/wlkatapython
python3 -c "import wlkatapython; print(wlkatapython.__version__)"
```

The expected output is `1.0.0`. The SDK already depends on `pyserial`.

## Build

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select \
  wlkata_miromax_interfaces \
  wlkata_miromax_description \
  wlkata_miromax_parallel_gripper \
  wlkata_miromax_server
source install/setup.bash
```

## Launch

GUI and RViz without the real arm:

```bash
ros2 launch wlkata_miromax_server bringup_sim.launch.py
```

GUI, RViz, and the real arm:

```bash
ros2 launch wlkata_miromax_server bringup_real.launch.py
```

`bringup_real.launch.py` accepts `serial_port`. The default is `auto`. To use a specific device:

```bash
ros2 launch wlkata_miromax_server bringup_real.launch.py serial_port:=/dev/ttyACM0
```

Check the current device name with `ls -l /dev/serial/by-id/`.

`bringup_sim.launch.py` starts the server in simulation. The serial port is not opened, and the SDK is not required.

Only one server can run at a time. Stop the previous `bringup_sim.launch.py` or `bringup_real.launch.py` before starting the other. Two servers both publish `/joint_states`, and RViz then jumps between the two poses.

Both launch files open **MiroMax Joint Control**. Sliders are targets. **Command** is the current command, **Actual** is robot feedback. After Home, Zero, or Stop, the GUI refreshes when the controller is Idle. The gripper row selects port 20, 21, 22, or 23. **Open** and **Close** call `/miromax/set_gripper`.

Server only, without GUI or RViz:

```bash
ros2 launch wlkata_miromax_server miromax_server.launch.py simulate:=true
ros2 launch wlkata_miromax_server miromax_server.launch.py serial_port:=auto
```

If the server is already running, start the display separately:

```bash
ros2 launch wlkata_miromax_description display_with_gripper.launch.py real_robot:=true
```

`display_with_gripper.launch.py` is visualization-only by default. Pass `real_robot:=true` when the server is running, otherwise the GUI and the server both publish `/joint_states`.

## Hardware

`serial_port` defaults to `auto`, which selects the Espressif UART `303A:1001`. QinHeng `1A86:55D3` can also answer, but status is less reliable. `/dev/ttyACM*` numbers change after a USB replug. Prefer:

```bash
ls -l /dev/serial/by-id/
```

After power-up the controller is often in `Alarm`. Speed and motion commands are rejected until homing:

```bash
ros2 service call /miromax/homing std_srvs/srv/Trigger {}
```

Serial defaults live in `wlkata_miromax_server/config/miromax_server.yaml`. Real-robot commands go through **wlkatapython 1.0.0**:

- Default speed: `speed(4000)` -> `F4000`
- Joint motion: `write_angle` -> `G09 G90 ...`
- Homing: `homing(8)` -> `$h`
- Stop: pause `!`, then stop `%`
- Electric gripper: `gripper(1)` open, `gripper(2)` close; ports 20/21/22/23

## Interfaces

| Name | Type | Purpose |
|------|------|---------|
| `/joint_states` | Topic | Current joint positions in radians, published only by the server |
| `/miromax/joint_command` | Topic `JointState` | Arm slider targets |
| `/miromax/feedback_joint_states` | Topic `JointState` | Feedback used by the GUI |
| `/miromax/controller_state` | Topic `String` | Controller state such as Idle, Run, or Alarm |
| `/miromax/go_joints` | Service `GoJoints` | Six-axis point-to-point move, radians |
| `/miromax/set_gripper` | Service `SetGripper` | `opening` < 0.5 close, >= 0.5 open; `pin` 20-23, or 0 to keep the current port |
| `/miromax/homing` | Service `Trigger` | Home the arm |
| `/miromax/zero` | Service `Trigger` | Move to the joint-zero pose |
| `/miromax/stop` | Service `Trigger` | Stop the current motion |
| `miromax_group_controller/follow_joint_trajectory` | Action | MoveIt trajectory execution |

Only one motion request is accepted at a time. A second request returns `robot is busy`. `/miromax/stop` can interrupt the current motion.

## Examples

```bash
ros2 service call /miromax/go_joints wlkata_miromax_interfaces/srv/GoJoints "{positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], wait: true}"

ros2 service call /miromax/set_gripper wlkata_miromax_interfaces/srv/SetGripper "{opening: 1.0, wait: true, pin: 20}"

ros2 service call /miromax/homing std_srvs/srv/Trigger {}
ros2 service call /miromax/stop std_srvs/srv/Trigger {}

ros2 topic echo /joint_states
```

## License

Copyright 2026 WLKATA. Apache License 2.0. See [LICENSE](LICENSE).
