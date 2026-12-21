"""Slider GUI that commands the real arm without being overwritten by feedback."""

from __future__ import annotations

import threading
import time
import tkinter as tk
from tkinter import ttk
from typing import Dict, List, Optional

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from wlkata_miromax_interfaces.srv import SetGripper


ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
GRIPPER_JOINTS = ['tool_base_to_finger_left', 'tool_base_to_finger_right']
GRIPPER_PORTS = ('20', '21', '22', '23')
JOINT_LIMITS = {
    'joint1': (-2.914, 2.897),
    'joint2': (-1.3963, 1.7453),
    'joint3': (-1.3963, 1.2217),
    'joint4': (-2.74, 2.722),
    'joint5': (-3.665, 0.462),
    'joint6': (-6.283, 6.283),
}


def snap_gripper(opening: float) -> float:
    return 1.0 if float(opening) >= 0.5 else 0.0


def gripper_label(opening: float) -> str:
    return 'Open' if snap_gripper(opening) >= 0.5 else 'Closed'


class JointCommandGui(Node):
    def __init__(self):
        super().__init__('miromax_joint_command_gui')
        self.declare_parameter('joint_command_topic', '/miromax/joint_command')
        self.declare_parameter('joint_state_topic', '/joint_states')
        self.declare_parameter('controller_state_topic', '/miromax/controller_state')
        self.declare_parameter('gripper_max_opening_m', 0.026)
        self.declare_parameter('gripper_pin', 20)

        self.command_topic = str(self.get_parameter('joint_command_topic').value)
        self.state_topic = str(self.get_parameter('joint_state_topic').value)
        self.controller_state_topic = str(
            self.get_parameter('controller_state_topic').value)
        self.gripper_max_opening_m = float(
            self.get_parameter('gripper_max_opening_m').value)

        self._lock = threading.Lock()
        self._latest_state: Optional[Dict[str, float]] = None
        self._controller_state = ''
        self._synced = False
        self._dragging = False
        self._hold_commands = False
        self._await_idle_sync = False
        self._saw_motion = False
        self._sync_deadline = 0.0
        self._widgets_need_sync = False
        self._command = {name: 0.0 for name in ARM_JOINTS}
        self._gripper_opening = 0.0
        self._gripper_pin = int(self.get_parameter('gripper_pin').value)
        if str(self._gripper_pin) not in GRIPPER_PORTS:
            self._gripper_pin = 20

        self._pub = self.create_publisher(JointState, self.command_topic, 10)
        self.create_subscription(
            JointState, self.state_topic, self._on_joint_state, 10)
        self.create_subscription(
            String, self.controller_state_topic, self._on_controller_state, 10)
        self.create_timer(0.1, self._publish_command)
        self.create_timer(0.1, self._maybe_sync_when_idle)

        self._homing = self.create_client(Trigger, '/miromax/homing')
        self._zero = self.create_client(Trigger, '/miromax/zero')
        self._stop = self.create_client(Trigger, '/miromax/stop')
        self._set_gripper = self.create_client(SetGripper, '/miromax/set_gripper')
        self._set_server_params = self.create_client(
            SetParameters, '/wlkata_miromax_server/set_parameters')

    def _controller_idle(self) -> bool:
        state = str(self._controller_state or '')
        return state.startswith('Idle') or state.startswith('Hold:0')

    def _on_controller_state(self, msg: String) -> None:
        with self._lock:
            self._controller_state = str(msg.data or '')
            if self._await_idle_sync and not self._controller_idle():
                self._saw_motion = True

    def _on_joint_state(self, msg: JointState) -> None:
        mapping = {
            name: float(pos)
            for name, pos in zip(msg.name, msg.position)
        }
        if not all(name in mapping for name in ARM_JOINTS):
            return
        with self._lock:
            self._latest_state = mapping
            if not self._synced:
                for name in ARM_JOINTS:
                    self._command[name] = mapping[name]
                left = mapping.get(GRIPPER_JOINTS[0], 0.0)
                self._gripper_opening = snap_gripper(
                    -left / max(self.gripper_max_opening_m, 1e-6))
                self._synced = True

    def snapshot(self) -> dict:
        with self._lock:
            widgets_need_sync = self._widgets_need_sync
            self._widgets_need_sync = False
            return {
                'synced': self._synced,
                'dragging': self._dragging,
                'command': dict(self._command),
                'opening': self._gripper_opening,
                'state': None if self._latest_state is None else dict(self._latest_state),
                'controller_state': self._controller_state,
                'widgets_need_sync': widgets_need_sync,
                'hold_commands': self._hold_commands,
                'gripper_pin': self._gripper_pin,
            }

    def set_dragging(self, dragging: bool) -> None:
        with self._lock:
            self._dragging = dragging

    def set_joint(self, name: str, value: float) -> None:
        with self._lock:
            self._command[name] = float(value)

    def set_gripper(self, opening: float) -> None:
        with self._lock:
            self._gripper_opening = snap_gripper(opening)
            pin = self._gripper_pin
        self._apply_server_pin(pin)
        self._send_gripper(opening, pin)

    def set_gripper_pin(self, pin: int) -> None:
        pin = int(pin)
        if str(pin) not in GRIPPER_PORTS:
            pin = 20
        with self._lock:
            self._gripper_pin = pin
        self._apply_server_pin(pin)

    def _apply_server_pin(self, pin: int) -> None:
        if not self._set_server_params.service_is_ready():
            return
        param = Parameter()
        param.name = 'gripper_pin'
        param.value = ParameterValue(
            type=ParameterType.PARAMETER_INTEGER, integer_value=int(pin))
        request = SetParameters.Request()
        request.parameters = [param]
        self._set_server_params.call_async(request)

    def _send_gripper(self, opening: float, pin: int) -> None:
        if not self._set_gripper.service_is_ready():
            self.get_logger().warn('/miromax/set_gripper is not ready')
            return
        request = SetGripper.Request()
        request.opening = snap_gripper(opening)
        request.wait = False
        request.pin = int(pin)
        future = self._set_gripper.call_async(request)
        future.add_done_callback(
            lambda fut, opening=snap_gripper(opening), pin=int(pin), retries=4:
            self._on_gripper_done(fut, opening, pin, retries))

    def _on_gripper_done(self, future, opening: float, pin: int, retries: int) -> None:
        try:
            result = future.result()
            if result is not None and result.success:
                return
            message = '' if result is None else str(result.message)
            if retries > 0 and 'busy' in message:
                time.sleep(0.05)
                self._send_gripper_retry(opening, pin, retries - 1)
                return
            self.get_logger().warn(f'gripper failed: {message}')
        except Exception as exc:
            self.get_logger().warn(f'gripper service failed: {exc}')

    def _send_gripper_retry(self, opening: float, pin: int, retries: int) -> None:
        if not self._set_gripper.service_is_ready():
            return
        request = SetGripper.Request()
        request.opening = snap_gripper(opening)
        request.wait = False
        request.pin = int(pin)
        future = self._set_gripper.call_async(request)
        future.add_done_callback(
            lambda fut, opening=opening, pin=pin, retries=retries:
            self._on_gripper_done(fut, opening, pin, retries))

    def sync_from_robot(self) -> bool:
        with self._lock:
            if self._latest_state is None:
                return False
            for name in ARM_JOINTS:
                self._command[name] = self._latest_state[name]
            left = self._latest_state.get(GRIPPER_JOINTS[0], 0.0)
            self._gripper_opening = snap_gripper(
                -left / max(self.gripper_max_opening_m, 1e-6))
            self._synced = True
            self._widgets_need_sync = True
            return True

    def _publish_command(self) -> None:
        with self._lock:
            if not self._synced or self._hold_commands:
                return
            command = dict(self._command)
            opening = self._gripper_opening
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        left = -opening * self.gripper_max_opening_m
        msg.name = ARM_JOINTS + GRIPPER_JOINTS
        msg.position = [command[name] for name in ARM_JOINTS] + [left, -left]
        self._pub.publish(msg)

    def call_trigger(self, client, sync_after: bool = False) -> None:
        if not client.service_is_ready():
            self.get_logger().warn(f'{client.srv_name} is not ready')
            return
        if sync_after:
            with self._lock:
                # Pause old slider commands until the arm is idle and the
                # readback / sliders have been pulled to the real pose.
                self._hold_commands = True
                self._await_idle_sync = True
                self._saw_motion = not self._controller_idle()
                self._sync_deadline = time.time() + 100.0
        future = client.call_async(Trigger.Request())
        future.add_done_callback(
            lambda fut, sync=sync_after: self._on_trigger_done(fut, sync))

    def _on_trigger_done(self, future, sync_after: bool) -> None:
        try:
            result = future.result()
            if result is not None and not result.success:
                self.get_logger().warn(
                    f'button failed: {result.message}')
        except Exception as exc:
            self.get_logger().warn(f'button service failed: {exc}')
        if not sync_after:
            return
        # Service returns after the server has queried Idle. Finish the GUI
        # update on the next idle check instead of blocking the ROS spinner.
        with self._lock:
            self._await_idle_sync = True
            if self._controller_idle():
                self._saw_motion = True

    def _maybe_sync_when_idle(self) -> None:
        with self._lock:
            waiting = self._await_idle_sync
            idle = self._controller_idle()
            saw_motion = self._saw_motion
            deadline = self._sync_deadline
            has_state = self._latest_state is not None
        if not waiting:
            return
        timed_out = time.time() >= deadline
        if has_state and idle and (saw_motion or timed_out):
            self.sync_from_robot()
            with self._lock:
                self._await_idle_sync = False
                self._hold_commands = False
                self._saw_motion = False
            return
        if timed_out:
            with self._lock:
                self._await_idle_sync = False
                self._hold_commands = False
                self._saw_motion = False


JOINT_LABELS = {
    'joint1': 'J1',
    'joint2': 'J2',
    'joint3': 'J3',
    'joint4': 'J4',
    'joint5': 'J5',
    'joint6': 'J6',
    'gripper': 'Gripper',
}


class SliderApp:
    def __init__(self, node: JointCommandGui):
        self.node = node
        self.root = tk.Tk()
        self.root.title('MiroMax Joint Control')
        self.root.geometry('740x500')
        self.root.minsize(700, 480)
        self.root.configure(bg='#eef2f6')

        self.cmd_vars: Dict[str, tk.DoubleVar] = {}
        self.cmd_text_vars: Dict[str, tk.StringVar] = {}
        self.state_vars: Dict[str, tk.StringVar] = {}
        self.scales: Dict[str, ttk.Scale] = {}
        self.action_buttons: List[tk.Button] = []
        self.gripper_open_btn: Optional[tk.Button] = None
        self.gripper_close_btn: Optional[tk.Button] = None
        self.gripper_port_var = tk.StringVar(
            value=str(self.node.snapshot().get('gripper_pin', 20)))
        self._updating_widgets = False
        self.status_var = tk.StringVar(value='Waiting')
        self.hint_var = tk.StringVar(
            value='Sliders send target positions. Actual values are live robot feedback.')

        self._build_style()
        self._build_header()
        self._build_table()
        self._build_actions()

        self.root.protocol('WM_DELETE_WINDOW', self._close)
        self.root.after(100, self._refresh)

    def _build_style(self) -> None:
        style = ttk.Style(self.root)
        style.theme_use('clam')
        style.configure('App.TFrame', background='#eef2f6')
        style.configure('Card.TFrame', background='#ffffff')
        style.configure(
            'Header.TLabel', background='#eef2f6', foreground='#111827',
            font=('DejaVu Sans', 16, 'bold'))
        style.configure(
            'Sub.TLabel', background='#eef2f6', foreground='#4b5563',
            font=('DejaVu Sans', 9))
        style.configure(
            'Col.TLabel', background='#ffffff', foreground='#6b7280',
            font=('DejaVu Sans', 9, 'bold'))
        style.configure(
            'Name.TLabel', background='#ffffff', foreground='#111827',
            font=('DejaVu Sans', 10, 'bold'))
        style.configure(
            'Value.TLabel', background='#ffffff', foreground='#111827',
            font=('DejaVu Sans Mono', 10))
        style.configure(
            'Actual.TLabel', background='#ffffff', foreground='#1d4ed8',
            font=('DejaVu Sans Mono', 10))
        style.configure(
            'Hint.TLabel', background='#eef2f6', foreground='#4b5563',
            font=('DejaVu Sans', 9))
        style.configure(
            'Horizontal.TScale', background='#ffffff', troughcolor='#dbe3ee')

    def _build_header(self) -> None:
        header = ttk.Frame(self.root, style='App.TFrame')
        header.pack(fill='x', padx=18, pady=(16, 8))
        left = ttk.Frame(header, style='App.TFrame')
        left.pack(side='left', fill='x', expand=True)
        ttk.Label(left, text='MiroMax Joint Control', style='Header.TLabel').pack(
            anchor='w')
        ttk.Label(
            left,
            text='Drag a slider to command the arm. Home, Zero, and Stop refresh after Idle.',
            style='Sub.TLabel',
        ).pack(anchor='w', pady=(2, 0))
        self.status_label = tk.Label(
            header, textvariable=self.status_var, bg='#dbeafe', fg='#1e3a8a',
            font=('DejaVu Sans', 10, 'bold'), padx=10, pady=4)
        self.status_label.pack(side='right', padx=(12, 0))

    def _build_table(self) -> None:
        card = tk.Frame(self.root, bg='#ffffff', highlightbackground='#d5dde8',
                        highlightthickness=1)
        card.pack(fill='x', padx=18, pady=8)
        inner = ttk.Frame(card, style='Card.TFrame')
        inner.pack(fill='x', padx=12, pady=10)

        header = ttk.Frame(inner, style='Card.TFrame')
        header.pack(fill='x', pady=(0, 6))
        ttk.Label(header, text='Joint', width=8, style='Col.TLabel').pack(side='left')
        ttk.Label(header, text='Target', style='Col.TLabel').pack(
            side='left', padx=(8, 0))
        ttk.Label(header, text='Actual', width=10, style='Col.TLabel').pack(
            side='right')
        ttk.Label(header, text='Command', width=10, style='Col.TLabel').pack(
            side='right', padx=(0, 8))

        for name in ARM_JOINTS:
            lower, upper = JOINT_LIMITS[name]
            self._add_row(inner, name, lower, upper)
        ttk.Separator(inner, orient='horizontal').pack(fill='x', pady=8)
        self._add_gripper_row(inner)

    def _build_actions(self) -> None:
        bar = ttk.Frame(self.root, style='App.TFrame')
        bar.pack(fill='x', padx=18, pady=(4, 8))
        self._add_action_button(
            bar, 'Home', '#1d4ed8',
            lambda: self.node.call_trigger(self.node._homing, sync_after=True))
        self._add_action_button(
            bar, 'Zero', '#0f766e',
            lambda: self.node.call_trigger(self.node._zero, sync_after=True))
        self._add_action_button(
            bar, 'Stop', '#b91c1c',
            lambda: self.node.call_trigger(self.node._stop, sync_after=True),
            side='right')
        ttk.Label(self.root, textvariable=self.hint_var, style='Hint.TLabel').pack(
            fill='x', padx=18, pady=(0, 14))

    def _add_action_button(
            self, parent, text: str, color: str, command, side: str = 'left') -> None:
        button = tk.Button(
            parent, text=text, command=command, bg=color, fg='#ffffff',
            activebackground=color, activeforeground='#ffffff',
            relief='flat', bd=0, padx=16, pady=7,
            font=('DejaVu Sans', 10, 'bold'), cursor='hand2')
        button.pack(side=side, padx=(0, 8) if side == 'left' else (8, 0))
        self.action_buttons.append(button)

    def _add_row(self, parent, name: str, lower: float, upper: float) -> None:
        row = ttk.Frame(parent, style='Card.TFrame')
        row.pack(fill='x', pady=4)
        ttk.Label(
            row, text=JOINT_LABELS[name], width=8, style='Name.TLabel').pack(
            side='left')
        actual = tk.StringVar(value='--')
        ttk.Label(
            row, textvariable=actual, width=10, style='Actual.TLabel',
            anchor='e').pack(side='right')
        command = tk.StringVar(value='--')
        ttk.Label(
            row, textvariable=command, width=10, style='Value.TLabel',
            anchor='e').pack(side='right', padx=(0, 8))
        var = tk.DoubleVar(value=0.0)
        scale = ttk.Scale(
            row, from_=lower, to=upper, orient='horizontal', variable=var,
            command=lambda value, n=name: self._on_slide(n, value),
        )
        scale.pack(side='left', fill='x', expand=True, padx=8)
        scale.bind('<ButtonPress-1>', lambda _e: self.node.set_dragging(True))
        scale.bind('<ButtonRelease-1>', lambda _e: self.node.set_dragging(False))
        self.cmd_vars[name] = var
        self.cmd_text_vars[name] = command
        self.state_vars[name] = actual
        self.scales[name] = scale

    def _add_gripper_row(self, parent) -> None:
        row = ttk.Frame(parent, style='Card.TFrame')
        row.pack(fill='x', pady=4)
        ttk.Label(row, text='Gripper', width=8, style='Name.TLabel').pack(side='left')
        actual = tk.StringVar(value='--')
        ttk.Label(
            row, textvariable=actual, width=10, style='Actual.TLabel',
            anchor='e').pack(side='right')
        command = tk.StringVar(value='--')
        ttk.Label(
            row, textvariable=command, width=10, style='Value.TLabel',
            anchor='e').pack(side='right', padx=(0, 8))
        controls = ttk.Frame(row, style='Card.TFrame')
        controls.pack(side='left', fill='x', expand=True, padx=8)
        ttk.Label(controls, text='Port', style='Name.TLabel').pack(side='left')
        port = ttk.Combobox(
            controls, width=4, values=GRIPPER_PORTS, state='readonly',
            textvariable=self.gripper_port_var)
        port.pack(side='left', padx=(6, 10))
        port.bind('<<ComboboxSelected>>', self._on_gripper_port)
        self.gripper_open_btn = tk.Button(
            controls, text='Open', command=lambda: self._set_gripper_command(1.0),
            bg='#1d4ed8', fg='#ffffff', activebackground='#1d4ed8',
            activeforeground='#ffffff', relief='flat', bd=0, padx=14, pady=4,
            font=('DejaVu Sans', 9, 'bold'), cursor='hand2')
        self.gripper_open_btn.pack(side='left', padx=(0, 8))
        self.gripper_close_btn = tk.Button(
            controls, text='Close', command=lambda: self._set_gripper_command(0.0),
            bg='#475569', fg='#ffffff', activebackground='#475569',
            activeforeground='#ffffff', relief='flat', bd=0, padx=14, pady=4,
            font=('DejaVu Sans', 9, 'bold'), cursor='hand2')
        self.gripper_close_btn.pack(side='left')
        self.cmd_text_vars['gripper'] = command
        self.state_vars['gripper'] = actual

    def _on_gripper_port(self, _event=None) -> None:
        self.node.set_gripper_pin(int(self.gripper_port_var.get()))

    def _set_gripper_command(self, opening: float) -> None:
        self.node.set_gripper_pin(int(self.gripper_port_var.get()))
        self.node.set_gripper(opening)
        self.cmd_text_vars['gripper'].set(gripper_label(opening))
        self._paint_gripper_buttons(opening)

    def _paint_gripper_buttons(self, opening: float) -> None:
        opened = snap_gripper(opening) >= 0.5
        if self.gripper_open_btn is not None:
            self.gripper_open_btn.configure(
                bg='#1d4ed8' if opened else '#94a3b8',
                activebackground='#1d4ed8' if opened else '#94a3b8')
        if self.gripper_close_btn is not None:
            self.gripper_close_btn.configure(
                bg='#0f766e' if not opened else '#94a3b8',
                activebackground='#0f766e' if not opened else '#94a3b8')

    def _on_slide(self, name: str, value: str) -> None:
        if self._updating_widgets:
            return
        number = float(value)
        self.node.set_joint(name, number)
        self.cmd_text_vars[name].set(f'{number:.3f}')

    def _apply_command_to_widgets(self) -> None:
        snap = self.node.snapshot()
        self._updating_widgets = True
        try:
            for name in ARM_JOINTS:
                value = snap['command'][name]
                self.cmd_vars[name].set(value)
                self.cmd_text_vars[name].set(f'{value:.3f}')
            opening = snap_gripper(snap['opening'])
            self.cmd_text_vars['gripper'].set(gripper_label(opening))
            self._paint_gripper_buttons(opening)
        finally:
            self._updating_widgets = False

    def _status_colors(self, state: str) -> tuple:
        text = str(state or '')
        if text.startswith('Idle'):
            return '#dcfce7', '#166534'
        if text.startswith('Run') or text.startswith('Home'):
            return '#fef3c7', '#92400e'
        if text.startswith('Alarm') or text.startswith('Hold'):
            return '#fee2e2', '#991b1b'
        return '#dbeafe', '#1e3a8a'

    def _refresh(self) -> None:
        snap = self.node.snapshot()
        if snap['widgets_need_sync'] or (snap['synced'] and not snap['dragging']):
            # Keep sliders on the held command. Feedback updates Actual only,
            # except after Home, Zero, or Stop finishes at Idle.
            self._apply_command_to_widgets()
        state = snap['state']
        if state is not None:
            for name in ARM_JOINTS:
                self.state_vars[name].set(f"{state.get(name, 0.0):.3f}")
            left = state.get(GRIPPER_JOINTS[0], 0.0)
            opening = snap_gripper(
                -left / max(self.node.gripper_max_opening_m, 1e-6))
            self.state_vars['gripper'].set(gripper_label(opening))

        controller = snap['controller_state'] or 'Waiting'
        self.status_var.set(controller)
        bg, fg = self._status_colors(controller)
        self.status_label.configure(bg=bg, fg=fg)

        busy = (not snap['synced']) or snap['hold_commands']
        for button in self.action_buttons:
            if button.cget('text') == 'Stop':
                button.configure(state='normal')
            else:
                button.configure(state='disabled' if busy else 'normal')
        if not snap['synced']:
            self.hint_var.set('Waiting for robot joint states...')
        elif snap['hold_commands']:
            self.hint_var.set('Waiting for Idle, then Target and Actual will refresh.')
        else:
            self.hint_var.set(
                'Sliders send target positions. Actual values are live robot feedback.')
        self.root.after(100, self._refresh)

    def _close(self) -> None:
        self.root.quit()

    def run(self) -> None:
        self.root.mainloop()


def main(args=None):
    rclpy.init(args=args)
    node = JointCommandGui()
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()
    app = SliderApp(node)
    try:
        app.run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
