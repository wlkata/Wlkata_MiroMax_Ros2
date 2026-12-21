"""MiroMax robot server: one serial owner for GUI, MoveIt and custom nodes."""

from __future__ import annotations

import math
import threading
import time
from typing import List, Optional, Sequence

import rclpy
from control_msgs.action import FollowJointTrajectory
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from wlkata_miromax_interfaces.srv import GoJoints, SetGripper

from wlkata_miromax_server.serial_client import (
    SERVER_LOCK_PATH,
    ExclusiveFileLock,
    MiroMaxHardware,
)


ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
GRIPPER_JOINTS = ['tool_base_to_finger_left', 'tool_base_to_finger_right']
GRIPPER_PINS = (20, 21, 22, 23)
JOINT_LIMITS = {
    'joint1': (-2.914, 2.897),
    'joint2': (-1.3963, 1.7453),
    'joint3': (-1.3963, 1.2217),
    'joint4': (-2.74, 2.722),
    'joint5': (-3.665, 0.462),
    'joint6': (-6.283, 6.283),
}


def rad_to_deg(values: Sequence[float]) -> List[float]:
    return [v * 180.0 / math.pi for v in values]


def deg_to_rad(values: Sequence[float]) -> List[float]:
    return [v * math.pi / 180.0 for v in values]


class MiroMaxServer(Node):
    def __init__(self):
        super().__init__('wlkata_miromax_server')

        self.declare_parameter('serial_port', 'auto')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('timeout', 1.0)
        self.declare_parameter('simulate', False)
        self.declare_parameter('sdk_debug', False)
        self.declare_parameter('status_hz', 5.0)
        self.declare_parameter('speed', 4000.0)
        self.declare_parameter('idle_timeout', 30.0)
        self.declare_parameter('homing_mode', 8)
        self.declare_parameter('gripper_max_opening_m', 0.026)
        self.declare_parameter('gripper_pin', 20)
        self.declare_parameter('gripper_speed', 5)
        self.declare_parameter('execute_all_trajectory_points', True)
        self.declare_parameter('follow_joint_command', True)
        self.declare_parameter('joint_command_topic', '/miromax/joint_command')
        self.declare_parameter('joint_command_deadband', 0.015)
        self.declare_parameter('joint_command_debounce', 0.2)

        self.serial_port = self.get_parameter('serial_port').value
        self.baud_rate = int(self.get_parameter('baud_rate').value)
        self.timeout = float(self.get_parameter('timeout').value)
        self.simulate = bool(self.get_parameter('simulate').value)
        self.sdk_debug = bool(self.get_parameter('sdk_debug').value)
        self.status_hz = float(self.get_parameter('status_hz').value)
        self.speed = float(self.get_parameter('speed').value)
        self.idle_timeout = float(self.get_parameter('idle_timeout').value)
        self.homing_mode = int(self.get_parameter('homing_mode').value)
        self.gripper_max_opening_m = float(
            self.get_parameter('gripper_max_opening_m').value)
        self.gripper_pin = self._normalize_gripper_pin(
            self.get_parameter('gripper_pin').value)
        self.gripper_speed = int(self.get_parameter('gripper_speed').value)
        self.add_on_set_parameters_callback(self._on_set_parameters)
        self.execute_all_trajectory_points = bool(
            self.get_parameter('execute_all_trajectory_points').value)
        self.follow_joint_command = bool(
            self.get_parameter('follow_joint_command').value)
        self.joint_command_topic = str(
            self.get_parameter('joint_command_topic').value)
        self.joint_command_deadband = float(
            self.get_parameter('joint_command_deadband').value)
        self.joint_command_debounce = float(
            self.get_parameter('joint_command_debounce').value)

        self._cb_group = ReentrantCallbackGroup()
        self._status_group = MutuallyExclusiveCallbackGroup()
        self._motion_lock = threading.Lock()
        self._cmd_lock = threading.Lock()
        self._busy = False
        self._stop_requested = False
        self._controller_state = 'Idle'
        self._arm_positions = [0.0] * 6
        self._gripper_opening = 0.0
        self._latest_cmd: Optional[dict] = None
        self._cmd_baseline: Optional[dict] = None
        self._cmd_synced = False
        self._last_sent_cmd: Optional[dict] = None
        self._cmd_stamp = 0.0

        self._serial: Optional[MiroMaxHardware] = None
        self._status_fail_count = 0
        self._last_reconnect = 0.0
        self._instance_lock = ExclusiveFileLock(
            SERVER_LOCK_PATH,
            'Another MiroMax server is already running. '
            'Stop the previous bringup before launching again.',
        )
        self._instance_lock.acquire()
        self._connect_hardware()

        self._joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        # Separate feedback topic so GUI source_list is not remapped with joint_states.
        self._feedback_pub = self.create_publisher(
            JointState, '/miromax/feedback_joint_states', 10)
        self._state_pub = self.create_publisher(
            String, '/miromax/controller_state', 10)
        period = 1.0 / max(self.status_hz, 1.0)
        # Status queries share the UART. Keep them on one exclusive group so
        # 10 Hz polls cannot overlap and stall Open/Close behind a lock queue.
        # Parameter services stay on the default group and remain responsive.
        self._status_timer = self.create_timer(
            period, self._on_status_timer, callback_group=self._status_group)

        self.create_service(
            GoJoints, '/miromax/go_joints', self._on_go_joints,
            callback_group=self._cb_group)
        self.create_service(
            SetGripper, '/miromax/set_gripper', self._on_set_gripper,
            callback_group=self._cb_group)
        self.create_service(
            Trigger, '/miromax/homing', self._on_homing,
            callback_group=self._cb_group)
        self.create_service(
            Trigger, '/miromax/stop', self._on_stop,
            callback_group=self._cb_group)
        self.create_service(
            Trigger, '/miromax/zero', self._on_zero,
            callback_group=self._cb_group)

        self._traj_server = ActionServer(
            self,
            FollowJointTrajectory,
            'miromax_group_controller/follow_joint_trajectory',
            execute_callback=self._execute_trajectory,
            goal_callback=self._on_traj_goal,
            cancel_callback=self._on_traj_cancel,
            callback_group=self._cb_group,
        )

        if self.follow_joint_command:
            self.create_subscription(
                JointState,
                self.joint_command_topic,
                self._on_joint_command,
                10,
                callback_group=self._cb_group,
            )

        mode = 'simulate' if self.simulate else f'serial {self.serial_port}'
        self.get_logger().info(f'MiroMax server ready ({mode})')
        self.get_logger().info(
            'Services: /miromax/go_joints, /miromax/set_gripper, '
            '/miromax/homing, /miromax/stop, /miromax/zero')
        self.get_logger().info(
            'Action: miromax_group_controller/follow_joint_trajectory')
        if self.follow_joint_command:
            self.get_logger().info(
                f'GUI command topic: {self.joint_command_topic}')

    def _normalize_gripper_pin(self, pin) -> int:
        value = int(pin)
        if value not in GRIPPER_PINS:
            raise ValueError('gripper pin must be 20, 21, 22 or 23')
        return value

    def _resolve_gripper_pin(self, pin) -> int:
        value = int(pin)
        if value == 0:
            value = int(self.get_parameter('gripper_pin').value)
        return self._normalize_gripper_pin(value)

    def _remember_gripper_pin(self, pin: int) -> int:
        pin = self._normalize_gripper_pin(pin)
        self.gripper_pin = pin
        if int(self.get_parameter('gripper_pin').value) != pin:
            self.set_parameters([
                rclpy.parameter.Parameter(
                    'gripper_pin', rclpy.Parameter.Type.INTEGER, pin)
            ])
        return pin

    def _on_set_parameters(self, params):
        for param in params:
            if param.name != 'gripper_pin':
                continue
            try:
                self.gripper_pin = self._normalize_gripper_pin(param.value)
            except (TypeError, ValueError):
                return SetParametersResult(
                    successful=False,
                    reason='gripper pin must be 20, 21, 22 or 23')
        return SetParametersResult(successful=True)

    def _connect_hardware(self) -> None:
        if self.simulate:
            self.get_logger().warn('simulate=true, serial port will not be opened')
            return

        client = MiroMaxHardware(
            self.serial_port,
            self.baud_rate,
            self.timeout,
            self.idle_timeout,
            debug=self.sdk_debug,
        )
        try:
            client.open()
        except Exception as exc:
            self.get_logger().error(
                f'Failed to open {self.serial_port}: {exc}. '
                'Start with simulate:=true to run without hardware.')
            raise

        self._serial = client
        self.serial_port = client.port
        self.get_logger().info(
            f'SDK connected: {self.serial_port} @ {self.baud_rate}')
        status = self._query_status_locked()
        if status is None:
            self.get_logger().warn(
                'No status reply yet. Check the controller and "?" query.')
        else:
            self._apply_status(status)
            self.get_logger().info(
                f'Controller state: {self._controller_state}')
            if client.motion_blocked(self._controller_state):
                self.get_logger().warn(
                    'Controller is in Alarm/Lock. Speed and motion commands '
                    'are rejected until homing. Call: '
                    'ros2 service call /miromax/homing std_srvs/srv/Trigger {}')
                return

        try:
            client.set_speed(self.speed)
            self.get_logger().info(f'Speed set to F{int(round(self.speed))}')
        except Exception as exc:
            self.get_logger().warn(
                f'Set speed failed: {exc}. Server stays up; '
                'home the arm if it is in Alarm.')

    def _apply_status(self, status: dict) -> None:
        self._controller_state = str(status.get('state', self._controller_state))
        joints_deg = status.get('joints_deg')
        if joints_deg and len(joints_deg) >= 6:
            self._arm_positions = deg_to_rad(joints_deg[:6])

    def _query_status_locked(self) -> Optional[dict]:
        if self.simulate or self._serial is None:
            return {
                'state': 'Idle' if not self._busy else 'Run',
                'joints_deg': rad_to_deg(self._arm_positions),
            }
        # SDK transport already serializes UART I/O. Do not hold an extra lock
        # across wait_idle, otherwise stop/cancel cannot interrupt motion.
        try:
            status = self._serial.query_status()
        except Exception as exc:
            self.get_logger().warn(f'status query failed: {exc}')
            status = None
        if status is None:
            self._status_fail_count += 1
            now = time.time()
            # Reconnect is expensive. Doing it every few missed polls fights the
            # controller and makes GUI buttons look frozen.
            if (
                    not self._busy
                    and self._status_fail_count >= 8
                    and now - self._last_reconnect >= 2.0):
                self._last_reconnect = now
                try:
                    port = self._serial.reconnect()
                    self.serial_port = port
                    self._status_fail_count = 0
                    self.get_logger().warn(f'Serial reconnected: {port}')
                    status = self._serial.query_status()
                except Exception as exc:
                    self.get_logger().warn(f'serial reconnect failed: {exc}')
            return status
        self._status_fail_count = 0
        return status

    def _motion_blocked_message(self) -> Optional[str]:
        if self.simulate or self._serial is None:
            return None
        # Status timer already refreshes controller state. A second UART query
        # here waits behind the 10 Hz poll and makes Open/Close feel stalled.
        if self._serial.motion_blocked(self._controller_state):
            return (
                f'controller is {self._controller_state}; '
                'call /miromax/homing first')
        return None

    def _controller_blocked(self) -> bool:
        if self.simulate or self._serial is None:
            return False
        return self._serial.motion_blocked(self._controller_state)

    def _send_locked(self, fn, *args, **kwargs):
        return fn(*args, **kwargs)

    def _publish_joint_states(self) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        left = -(1.0 if self._gripper_opening >= 0.5 else 0.0) * self.gripper_max_opening_m
        msg.name = ARM_JOINTS + GRIPPER_JOINTS
        msg.position = list(self._arm_positions) + [left, -left]
        self._joint_pub.publish(msg)
        self._feedback_pub.publish(msg)
        state_msg = String()
        state_msg.data = str(self._controller_state)
        self._state_pub.publish(state_msg)

    def _refresh_robot_state(self) -> Optional[dict]:
        status = self._query_status_locked()
        if status is not None:
            self._apply_status(status)
        self._publish_joint_states()
        return status

    def _controller_idle(self) -> bool:
        state = str(self._controller_state or '')
        return state.startswith('Idle') or state.startswith('Hold:0')

    def _wait_until_idle_and_refresh(self, timeout_s: float) -> bool:
        deadline = time.time() + max(float(timeout_s), 1.0)
        while time.time() < deadline:
            self._refresh_robot_state()
            if self._controller_idle():
                self._refresh_robot_state()
                return True
            time.sleep(0.08)
        self._refresh_robot_state()
        return self._controller_idle()

    def _on_status_timer(self) -> None:
        # Keep querying while moving so the GUI readback can follow the arm.
        # Slider follow stays paused until the current motion finishes.
        self._refresh_robot_state()
        if not self._busy:
            self._maybe_follow_joint_command()

    def _parse_joint_command(self, msg: JointState) -> Optional[dict]:
        if not msg.name or not msg.position:
            return None
        mapping = {
            name: float(pos)
            for name, pos in zip(msg.name, msg.position)
        }
        if not all(name in mapping for name in ARM_JOINTS):
            return None
        arm = [mapping[name] for name in ARM_JOINTS]
        opening = self._gripper_opening
        if GRIPPER_JOINTS[0] in mapping:
            left = mapping[GRIPPER_JOINTS[0]]
            opening = 1.0 if (-left / max(self.gripper_max_opening_m, 1e-6)) >= 0.5 else 0.0
        return {'arm': arm, 'opening': opening}

    def _cmd_close(self, left: dict, right: dict) -> bool:
        arm_delta = max(
            abs(a - b) for a, b in zip(left['arm'], right['arm']))
        grip_same = (left['opening'] >= 0.5) == (right['opening'] >= 0.5)
        return arm_delta <= self.joint_command_deadband and grip_same

    def _current_cmd(self) -> dict:
        return {
            'arm': list(self._arm_positions),
            'opening': float(self._gripper_opening),
        }

    def _copy_cmd(self, cmd: Optional[dict]) -> Optional[dict]:
        if cmd is None:
            return None
        return {
            'arm': list(cmd['arm']),
            'opening': float(cmd['opening']),
        }

    def _hold_gui_until_moved(self) -> None:
        with self._cmd_lock:
            # Keep the pose the GUI was commanding. After zero/homing the sliders
            # may still show the old pose until the GUI syncs. Follow resumes
            # when the command matches the robot, or when the user actually
            # moves a slider.
            self._cmd_synced = False
            self._cmd_baseline = self._copy_cmd(self._latest_cmd)
            self._last_sent_cmd = None

    def _on_joint_command(self, msg: JointState) -> None:
        parsed = self._parse_joint_command(msg)
        if parsed is None:
            return
        with self._cmd_lock:
            changed = (
                self._latest_cmd is None
                or not self._cmd_close(parsed, self._latest_cmd)
            )
            self._latest_cmd = parsed
            if changed:
                self._cmd_stamp = time.time()

    def _maybe_follow_joint_command(self) -> None:
        if not self.follow_joint_command or self._busy or self._controller_blocked():
            return
        with self._cmd_lock:
            cmd = None if self._latest_cmd is None else {
                'arm': list(self._latest_cmd['arm']),
                'opening': float(self._latest_cmd['opening']),
            }
            stamp = self._cmd_stamp
            synced = self._cmd_synced
            last_sent = None if self._last_sent_cmd is None else {
                'arm': list(self._last_sent_cmd['arm']),
                'opening': float(self._last_sent_cmd['opening']),
            }
            baseline = self._copy_cmd(self._cmd_baseline)
        if cmd is None:
            return
        if time.time() - stamp < self.joint_command_debounce:
            return

        current = self._current_cmd()
        if not synced:
            # Wait until sliders match the real pose. GUI defaults are near zero
            # and must not yank the arm away from the home pose.
            if self._cmd_close(cmd, current):
                with self._cmd_lock:
                    self._cmd_synced = True
                    self._last_sent_cmd = cmd
                return
            # After zero/homing the GUI may still be publishing the old pose.
            # A real slider move changes that command, so resume following.
            if baseline is None or self._cmd_close(cmd, baseline):
                return
            with self._cmd_lock:
                self._cmd_synced = True

        if last_sent is not None and self._cmd_close(cmd, last_sent):
            return
        if self._cmd_close(cmd, current):
            with self._cmd_lock:
                self._last_sent_cmd = cmd
            return

        arm_changed = not self._cmd_close(
            {'arm': cmd['arm'], 'opening': current['opening']},
            current)
        if not arm_changed:
            # Gripper open/close is sent by /miromax/set_gripper only.
            with self._cmd_lock:
                self._last_sent_cmd = cmd
            return

        busy = self._try_begin_motion()
        if busy:
            return
        try:
            self._command_arm(cmd['arm'], wait=False)
            with self._cmd_lock:
                self._last_sent_cmd = cmd
        except Exception as exc:
            self.get_logger().error(f'joint command failed: {exc}')
            with self._cmd_lock:
                self._last_sent_cmd = cmd
        finally:
            self._end_motion()

    def _check_arm_positions(self, positions: Sequence[float]) -> Optional[str]:
        if len(positions) != 6:
            return f'expected 6 joint values, got {len(positions)}'
        for name, value in zip(ARM_JOINTS, positions):
            lower, upper = JOINT_LIMITS[name]
            if value < lower - 1e-3 or value > upper + 1e-3:
                return (
                    f'{name}={value:.4f} rad is outside '
                    f'[{lower:.4f}, {upper:.4f}]')
        return None

    def _try_begin_motion(self) -> Optional[str]:
        with self._motion_lock:
            if self._busy:
                return 'robot is busy'
            self._busy = True
            self._stop_requested = False
            return None

    def _end_motion(self) -> None:
        with self._motion_lock:
            self._busy = False
            self._stop_requested = False

    def _command_arm(self, positions_rad: Sequence[float], wait: bool) -> str:
        error = self._check_arm_positions(positions_rad)
        if error:
            raise ValueError(error)

        if self.simulate:
            self._arm_positions = list(positions_rad)
            self._controller_state = 'Idle'
            return 'simulated'

        blocked = self._motion_blocked_message()
        if blocked:
            raise RuntimeError(blocked)

        reply = self._send_locked(
            self._serial.move_joints_deg,
            rad_to_deg(positions_rad),
            wait,
        )
        if wait:
            status = self._query_status_locked()
            if status is not None:
                self._apply_status(status)
        return reply

    def _on_go_joints(self, request: GoJoints.Request, response: GoJoints.Response):
        busy = self._try_begin_motion()
        if busy:
            response.success = False
            response.message = busy
            return response
        try:
            reply = self._command_arm(request.positions, request.wait)
            response.success = True
            response.message = reply or 'ok'
            self._hold_gui_until_moved()
        except Exception as exc:
            response.success = False
            response.message = str(exc)
            self.get_logger().error(f'go_joints failed: {exc}')
        finally:
            self._end_motion()
        return response

    def _wait_until_free(self, timeout_s: float = 3.0) -> Optional[str]:
        deadline = time.time() + max(float(timeout_s), 0.1)
        while True:
            busy = self._try_begin_motion()
            if busy is None:
                return None
            if time.time() >= deadline:
                return busy
            time.sleep(0.04)

    def _on_set_gripper(
            self, request: SetGripper.Request, response: SetGripper.Response):
        busy = self._wait_until_free(3.0)
        if busy:
            response.success = False
            response.message = busy
            return response
        try:
            opening = 1.0 if float(request.opening) >= 0.5 else 0.0
            pin = self._remember_gripper_pin(self._resolve_gripper_pin(request.pin))
            if self.simulate:
                reply = 'simulated'
            else:
                blocked = self._motion_blocked_message()
                if blocked:
                    raise RuntimeError(blocked)
                reply = self._send_locked(
                    self._serial.set_gripper,
                    opening,
                    pin,
                    self.gripper_speed,
                )
            self._gripper_opening = opening
            response.success = True
            response.message = reply or 'ok'
        except Exception as exc:
            response.success = False
            response.message = str(exc)
            self.get_logger().error(f'set_gripper failed: {exc}')
        finally:
            self._end_motion()
        return response

    def _run_trigger_motion(self, action_name: str, hardware_fn) -> Trigger.Response:
        response = Trigger.Response()
        busy = self._try_begin_motion()
        if busy:
            response.success = False
            response.message = busy
            return response
        try:
            if self.simulate:
                if action_name == 'zero':
                    self._arm_positions = [0.0] * 6
                self._controller_state = 'Idle'
                reply = 'simulated'
                self._refresh_robot_state()
            else:
                if action_name == 'zero':
                    blocked = self._motion_blocked_message()
                    if blocked:
                        raise RuntimeError(blocked)
                reply = self._send_locked(hardware_fn)
                timeout_s = (
                    max(self.idle_timeout, 90.0)
                    if action_name == 'homing' else self.idle_timeout)
                if not self._wait_until_idle_and_refresh(timeout_s):
                    raise TimeoutError(
                        f'{action_name} finished without Idle, '
                        f'state={self._controller_state}')
                if action_name == 'homing' and self._serial is not None:
                    if not self._serial.motion_blocked(self._controller_state):
                        try:
                            self._serial.set_speed(self.speed)
                            self.get_logger().info(
                                f'Speed set to F{int(round(self.speed))}')
                        except Exception as exc:
                            self.get_logger().warn(
                                f'Set speed after homing failed: {exc}')
                        self._refresh_robot_state()
            response.success = True
            response.message = reply or 'ok'
            self._hold_gui_until_moved()
        except Exception as exc:
            response.success = False
            response.message = str(exc)
            self.get_logger().error(f'{action_name} failed: {exc}')
        finally:
            self._end_motion()
        return response

    def _on_homing(self, _request, response):
        return self._run_trigger_motion(
            'homing', lambda: self._serial.homing(self.homing_mode, True))

    def _on_zero(self, _request, response):
        return self._run_trigger_motion(
            'zero', lambda: self._serial.zero(True))

    def _on_stop(self, _request, response):
        self._stop_requested = True
        try:
            if not self.simulate and self._serial is not None:
                self._send_locked(self._serial.stop)
            if not self._wait_until_idle_and_refresh(8.0):
                raise TimeoutError(
                    f'stop finished without Idle, state={self._controller_state}')
            self._hold_gui_until_moved()
            response.success = True
            response.message = 'stop sent'
        except Exception as exc:
            response.success = False
            response.message = str(exc)
            self.get_logger().error(f'stop failed: {exc}')
        return response

    def _on_traj_goal(self, goal_request):
        names = list(goal_request.trajectory.joint_names)
        missing = [name for name in ARM_JOINTS if name not in names]
        if missing:
            self.get_logger().error(f'trajectory missing joints: {missing}')
            return GoalResponse.REJECT
        if not goal_request.trajectory.points:
            self.get_logger().error('trajectory has no points')
            return GoalResponse.REJECT
        if self._busy:
            self.get_logger().error('reject trajectory: robot is busy')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_traj_cancel(self, _goal_handle):
        self._stop_requested = True
        if not self.simulate and self._serial is not None:
            try:
                self._send_locked(self._serial.stop)
            except Exception as exc:
                self.get_logger().warn(f'cancel stop failed: {exc}')
        return CancelResponse.ACCEPT

    def _point_to_arm(self, joint_names: Sequence[str], positions: Sequence[float]):
        mapping = dict(zip(joint_names, positions))
        return [float(mapping[name]) for name in ARM_JOINTS]

    def _execute_trajectory(self, goal_handle):
        result = FollowJointTrajectory.Result()
        busy = self._try_begin_motion()
        if busy:
            goal_handle.abort()
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = busy
            return result

        trajectory = goal_handle.request.trajectory
        points = list(trajectory.points)
        if not self.execute_all_trajectory_points and points:
            points = [points[-1]]

        try:
            for point in points:
                if goal_handle.is_cancel_requested or self._stop_requested:
                    goal_handle.canceled()
                    result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                    result.error_string = 'canceled'
                    return result

                target = self._point_to_arm(
                    trajectory.joint_names, point.positions)
                self._command_arm(target, wait=True)

                feedback = FollowJointTrajectory.Feedback()
                feedback.joint_names = ARM_JOINTS
                feedback.actual.positions = list(self._arm_positions)
                feedback.desired.positions = target
                goal_handle.publish_feedback(feedback)

            goal_handle.succeed()
            result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            result.error_string = 'ok'
            self._hold_gui_until_moved()
            return result
        except Exception as exc:
            self.get_logger().error(f'trajectory failed: {exc}')
            goal_handle.abort()
            result.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
            result.error_string = str(exc)
            return result
        finally:
            self._end_motion()

    def destroy_node(self):
        if self._serial is not None:
            self._serial.close()
        if getattr(self, '_instance_lock', None) is not None:
            self._instance_lock.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MiroMaxServer()
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
