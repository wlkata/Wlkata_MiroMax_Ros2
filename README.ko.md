# wlkata_miromax

언어: [English](README.md) | [中文](README.zh-CN.md) | [한국어](README.ko.md)

WLKATA MiroMax 로봇 팔과 전동 평행 그리퍼를 위한 ROS 2 Humble 패키지입니다.

시리얼 포트는 `wlkata_miromax_server` 노드 하나가 소유합니다. GUI, MoveIt, 사용자 노드는 이 서버를 통해 명령을 보냅니다.

실제 로봇 통신은 공식 WLKATA Python SDK **wlkatapython 1.0.0**에 의존합니다. 이 패키지는 해당 SDK 버전을 기준으로 작성되었습니다.

## 패키지

| 패키지 | 역할 |
|--------|------|
| `wlkata_miromax_description` | 로봇 팔 URDF, 메시, RViz 표시 |
| `wlkata_miromax_parallel_gripper` | 전동 평행 그리퍼 URDF 및 메시 |
| `wlkata_miromax_interfaces` | `GoJoints`, `SetGripper` 서비스 |
| `wlkata_miromax_server` | 시리얼 서버, 관절 GUI, 실제 로봇 런치 파일 |

이 네 패키지는 하나의 워크스페이스 폴더에 함께 두십시오. 예: `~/ros2_ws/src/wlkata_miromax`.

## 요구 사항

빌드하거나 실행하기 전에 아래 의존성을 설치하십시오. ROS 2 Humble은 이미 설치되어 있다고 가정합니다.

| 의존성 | 용도 |
|------|------|
| ROS 2 Humble | 모든 패키지 |
| `ros-humble-rviz2` | RViz |
| `ros-humble-robot-state-publisher` | `/joint_states`로 TF 발행 |
| `ros-humble-joint-state-publisher` | description 런치 파일 |
| `ros-humble-joint-state-publisher-gui` | 시각화 전용 슬라이더 |
| `ros-humble-xacro` | description 패키지 |
| `ros-humble-launch` / `ros-humble-launch-ros` | 런치 파일 |
| `ros-humble-control-msgs` / `ros-humble-trajectory-msgs` | MoveIt 궤적 액션 |
| `python3-serial` | SDK가 사용하는 시리얼 지원 |
| `python3-tk` | **MiroMax Joint Control** GUI |
| `python3-colcon-common-extensions` | `colcon build` |
| `python3-rosdep` | `package.xml` 의존성 설치 |
| **wlkatapython 1.0.0** | 실제 로봇 모드 |

`wlkatapython`은 `rosdep`으로 설치되지 않습니다. 실제 로봇 모드에는 공식 SDK **1.0.0**이 필요합니다. `bringup_sim.launch.py` 시뮬레이션은 SDK와 시리얼 포트가 필요 없습니다.

## 의존성 설치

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

`package.xml`에 적힌 나머지 ROS 의존성은 다음으로 설치합니다.

```bash
sudo rosdep init
rosdep update
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/wlkata_miromax --ignore-src -r -y
```

이 컴퓨터에서 이미 `sudo rosdep init`을 실행했다면 그 단계는 건너뛰십시오.

현재 사용자에게 시리얼 포트 권한을 준 뒤 로그아웃하고 다시 로그인하십시오.

```bash
sudo usermod -aG dialout $USER
```

실제 팔을 사용하기 전에 공식 SDK **wlkatapython 1.0.0**을 설치하십시오.

```bash
pip3 install -e /path/to/Wlkatapython-SDK/wlkatapython
python3 -c "import wlkatapython; print(wlkatapython.__version__)"
```

기대 출력은 `1.0.0`입니다. SDK는 이미 `pyserial`에 의존합니다.

## 빌드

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

## 실행

실제 로봇 없이 GUI와 RViz 실행:

```bash
ros2 launch wlkata_miromax_server bringup_sim.launch.py
```

GUI, RViz, 실제 로봇 실행:

```bash
ros2 launch wlkata_miromax_server bringup_real.launch.py
```

`bringup_real.launch.py`는 `serial_port`를 지정할 수 있습니다. 기본값은 `auto`입니다. 특정 장치를 쓰려면:

```bash
ros2 launch wlkata_miromax_server bringup_real.launch.py serial_port:=/dev/ttyACM0
```

현재 장치 이름은 `ls -l /dev/serial/by-id/`로 확인합니다.

`bringup_sim.launch.py`는 시뮬레이션으로 서버를 시작합니다. 시리얼 포트를 열지 않으며 SDK도 필요하지 않습니다.

서버는 한 번에 하나만 실행할 수 있습니다. 다른 런치를 시작하기 전에 이전 `bringup_sim.launch.py` 또는 `bringup_real.launch.py`를 중지하십시오. 서버가 두 개이면 `/joint_states`를 동시에 발행하고, RViz는 두 자세 사이를 오갑니다.

두 런치 모두 **MiroMax Joint Control**을 엽니다. 슬라이더는 목표값입니다. **Command**는 현재 명령이고, **Actual**은 로봇 피드백입니다. Home, Zero, Stop 이후에는 컨트롤러가 Idle이 되면 GUI가 새로고침됩니다. 그리퍼 행에서 포트 20, 21, 22, 23을 선택합니다. **Open**과 **Close**는 `/miromax/set_gripper`를 호출합니다.

GUI와 RViz 없이 서버만 실행:

```bash
ros2 launch wlkata_miromax_server miromax_server.launch.py simulate:=true
ros2 launch wlkata_miromax_server miromax_server.launch.py serial_port:=auto
```

서버가 이미 실행 중이면 표시만 따로 시작할 수 있습니다.

```bash
ros2 launch wlkata_miromax_description display_with_gripper.launch.py real_robot:=true
```

`display_with_gripper.launch.py`는 기본적으로 시각화만 합니다. 서버가 실행 중일 때는 `real_robot:=true`를 넘기십시오. 그렇지 않으면 GUI와 서버가 모두 `/joint_states`를 발행합니다.

## 하드웨어

`serial_port` 기본값은 `auto`이며, Espressif UART `303A:1001`을 선택합니다. QinHeng `1A86:55D3`도 응답할 수 있지만 상태 조회는 덜 안정적입니다. USB를 다시 꽂으면 `/dev/ttyACM*` 번호가 바뀝니다. 다음을 권장합니다.

```bash
ls -l /dev/serial/by-id/
```

전원을 켠 뒤 컨트롤러는 종종 `Alarm` 상태입니다. 원점 복귀 전에는 속도와 동작 명령이 거부됩니다.

```bash
ros2 service call /miromax/homing std_srvs/srv/Trigger {}
```

시리얼 기본값은 `wlkata_miromax_server/config/miromax_server.yaml`에 있습니다. 실제 로봇 명령은 **wlkatapython 1.0.0**을 통해 전달됩니다.

- 기본 속도: `speed(4000)` -> `F4000`
- 관절 동작: `write_angle` -> `G09 G90 ...`
- 원점 복귀: `homing(8)` -> `$h`
- 정지: 일시정지 `!`, 이어서 정지 `%`
- 전동 그리퍼: `gripper(1)` 열기, `gripper(2)` 닫기; 포트 20/21/22/23

## 인터페이스

| 이름 | 유형 | 용도 |
|------|------|------|
| `/joint_states` | Topic | 현재 관절 위치(라디안). 서버만 발행 |
| `/miromax/joint_command` | Topic `JointState` | 팔 슬라이더 목표값 |
| `/miromax/feedback_joint_states` | Topic `JointState` | GUI가 사용하는 피드백 |
| `/miromax/controller_state` | Topic `String` | Idle, Run, Alarm 같은 컨트롤러 상태 |
| `/miromax/go_joints` | Service `GoJoints` | 6축 점대점 이동, 라디안 |
| `/miromax/set_gripper` | Service `SetGripper` | `opening` < 0.5 닫기, >= 0.5 열기; `pin`은 20-23, 또는 현재 포트를 유지하려면 0 |
| `/miromax/homing` | Service `Trigger` | 로봇 팔 원점 복귀 |
| `/miromax/zero` | Service `Trigger` | 관절 원점 자세로 이동 |
| `/miromax/stop` | Service `Trigger` | 현재 동작 정지 |
| `miromax_group_controller/follow_joint_trajectory` | Action | MoveIt 궤적 실행 |

한 번에 하나의 동작 요청만 받습니다. 두 번째 요청은 `robot is busy`를 반환합니다. `/miromax/stop`은 현재 동작을 중단할 수 있습니다.

## 예제

```bash
ros2 service call /miromax/go_joints wlkata_miromax_interfaces/srv/GoJoints "{positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], wait: true}"

ros2 service call /miromax/set_gripper wlkata_miromax_interfaces/srv/SetGripper "{opening: 1.0, wait: true, pin: 20}"

ros2 service call /miromax/homing std_srvs/srv/Trigger {}
ros2 service call /miromax/stop std_srvs/srv/Trigger {}

ros2 topic echo /joint_states
```

## 라이선스

저작권은 WLKATA에 있습니다. Apache License 2.0. [LICENSE](LICENSE)를 참고하십시오. 라이선스 원문은 영어이며, 영어 텍스트가 기준입니다.
