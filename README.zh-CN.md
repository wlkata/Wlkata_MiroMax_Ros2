# wlkata_miromax

语言：[English](README.md) | [中文](README.zh-CN.md) | [한국어](README.ko.md)

用于 WLKATA MiroMax 机械臂和电动平行夹爪的 ROS 2 Humble 功能包。

串口由一个节点 `wlkata_miromax_server` 独占。GUI、MoveIt 和自定义节点都通过该服务器发送命令。

真机通信依托官方 WLKATA Python SDK **wlkatapython 1.0.0**。本套功能包按该 SDK 版本编写。

## 功能包

| 功能包 | 作用 |
|--------|------|
| `wlkata_miromax_description` | 机械臂 URDF、网格模型和 RViz 显示 |
| `wlkata_miromax_parallel_gripper` | 电动平行夹爪 URDF 和网格模型 |
| `wlkata_miromax_interfaces` | `GoJoints` 和 `SetGripper` 服务 |
| `wlkata_miromax_server` | 串口服务器、关节 GUI 和真机启动文件 |

请将这四个功能包一起放在同一个工作空间目录下，例如 `~/ros2_ws/src/wlkata_miromax`。

## 依赖

编译或启动前请先安装这些依赖。默认已经安装 ROS 2 Humble。

| 依赖 | 用途 |
|------|------|
| ROS 2 Humble | 全部功能包 |
| `ros-humble-rviz2` | RViz |
| `ros-humble-robot-state-publisher` | 根据 `/joint_states` 发布 TF |
| `ros-humble-joint-state-publisher` | 描述包启动文件 |
| `ros-humble-joint-state-publisher-gui` | 仅可视化时的滑条 |
| `ros-humble-xacro` | 描述包 |
| `ros-humble-launch` / `ros-humble-launch-ros` | 启动文件 |
| `ros-humble-control-msgs` / `ros-humble-trajectory-msgs` | MoveIt 轨迹动作 |
| `python3-serial` | SDK 使用的串口支持 |
| `python3-tk` | **MiroMax Joint Control** 界面 |
| `python3-colcon-common-extensions` | `colcon build` |
| `python3-rosdep` | 根据 `package.xml` 安装依赖 |
| **wlkatapython 1.0.0** | 真机模式 |

`wlkatapython` 不能由 `rosdep` 安装。真机模式需要官方 SDK **1.0.0**。`bringup_sim.launch.py` 仿真启动不需要 SDK，也不打开串口。

## 安装依赖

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

再根据 `package.xml` 安装其余 ROS 依赖：

```bash
sudo rosdep init
rosdep update
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/wlkata_miromax --ignore-src -r -y
```

如果本机已经执行过 `sudo rosdep init`，可跳过这一步。

给当前用户串口权限，然后注销并重新登录：

```bash
sudo usermod -aG dialout $USER
```

使用真机前安装官方 SDK **wlkatapython 1.0.0**：

```bash
pip3 install -e /path/to/Wlkatapython-SDK/wlkatapython
python3 -c "import wlkatapython; print(wlkatapython.__version__)"
```

期望输出为 `1.0.0`。该 SDK 已经依赖 `pyserial`。

## 编译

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

## 启动

不接真机，启动 GUI 和 RViz：

```bash
ros2 launch wlkata_miromax_server bringup_sim.launch.py
```

启动 GUI、RViz 和真机：

```bash
ros2 launch wlkata_miromax_server bringup_real.launch.py
```

`bringup_real.launch.py` 可以指定串口。默认是 `auto`。指定设备时：

```bash
ros2 launch wlkata_miromax_server bringup_real.launch.py serial_port:=/dev/ttyACM0
```

当前设备名可用 `ls -l /dev/serial/by-id/` 查看。

`bringup_sim.launch.py` 以仿真方式启动服务器，不打开串口，也不需要 SDK。

同一时间只能运行一个服务器。启动另一条之前，先停掉上一次的 `bringup_sim.launch.py` 或 `bringup_real.launch.py`。两个服务器会同时发布 `/joint_states`，RViz 就会在两组姿态之间来回跳。

这两条启动都会打开 **MiroMax Joint Control**。滑条表示目标值。**Command** 是当前指令，**Actual** 是机械臂反馈。执行 Home、Zero 或 Stop 后，GUI 会在控制器变为 Idle 时刷新。夹爪一行可选择端口 20、21、22 或 23。**Open** 和 **Close** 调用 `/miromax/set_gripper`。

只启动服务器、不打开 GUI 和 RViz：

```bash
ros2 launch wlkata_miromax_server miromax_server.launch.py simulate:=true
ros2 launch wlkata_miromax_server miromax_server.launch.py serial_port:=auto
```

如果服务器已经在运行，可单独启动显示：

```bash
ros2 launch wlkata_miromax_description display_with_gripper.launch.py real_robot:=true
```

`display_with_gripper.launch.py` 默认只做可视化。服务器已运行时请传入 `real_robot:=true`，否则 GUI 和服务器会同时发布 `/joint_states`。

## 硬件

`serial_port` 默认为 `auto`，会选择 Espressif UART `303A:1001`。QinHeng `1A86:55D3` 也可能应答，但状态更不稳定。USB 重新插拔后，`/dev/ttyACM*` 编号会变化。建议使用：

```bash
ls -l /dev/serial/by-id/
```

上电后控制器经常处于 `Alarm`。在回零之前，速度和运动命令会被拒绝：

```bash
ros2 service call /miromax/homing std_srvs/srv/Trigger {}
```

串口默认值在 `wlkata_miromax_server/config/miromax_server.yaml`。真机命令通过 **wlkatapython 1.0.0** 下发：

- 默认速度：`speed(4000)` -> `F4000`
- 关节运动：`write_angle` -> `G09 G90 ...`
- 回零：`homing(8)` -> `$h`
- 停止：先暂停 `!`，再停止 `%`
- 电动夹爪：`gripper(1)` 打开，`gripper(2)` 关闭；端口 20/21/22/23

## 接口

| 名称 | 类型 | 用途 |
|------|------|------|
| `/joint_states` | Topic | 当前关节位置，单位为弧度，仅由服务器发布 |
| `/miromax/joint_command` | Topic `JointState` | 机械臂滑条目标 |
| `/miromax/feedback_joint_states` | Topic `JointState` | GUI 使用的反馈 |
| `/miromax/controller_state` | Topic `String` | 控制器状态，例如 Idle、Run 或 Alarm |
| `/miromax/go_joints` | Service `GoJoints` | 六轴点到点运动，单位为弧度 |
| `/miromax/set_gripper` | Service `SetGripper` | `opening` < 0.5 关闭，>= 0.5 打开；`pin` 为 20-23，或 0 表示保持当前端口 |
| `/miromax/homing` | Service `Trigger` | 机械臂回零 |
| `/miromax/zero` | Service `Trigger` | 运动到关节零位 |
| `/miromax/stop` | Service `Trigger` | 停止当前运动 |
| `miromax_group_controller/follow_joint_trajectory` | Action | MoveIt 轨迹执行 |

同一时间只接受一条运动请求。第二条请求会返回 `robot is busy`。`/miromax/stop` 可以打断当前运动。

## 示例

```bash
ros2 service call /miromax/go_joints wlkata_miromax_interfaces/srv/GoJoints "{positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], wait: true}"

ros2 service call /miromax/set_gripper wlkata_miromax_interfaces/srv/SetGripper "{opening: 1.0, wait: true, pin: 20}"

ros2 service call /miromax/homing std_srvs/srv/Trigger {}
ros2 service call /miromax/stop std_srvs/srv/Trigger {}

ros2 topic echo /joint_states
```

## 许可证

版权归 WLKATA 所有。Apache License 2.0。见 [LICENSE](LICENSE)。许可证原文为英文，以英文文本为准。
