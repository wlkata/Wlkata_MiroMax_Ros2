"""Hardware adapter around the official WLKATA Python SDK 1.0.0 (MiroMax)."""

from __future__ import annotations

import fcntl
import os
import threading
import time
from typing import Optional

# Official MiroMax USB-UART. QinHeng adapters can also answer, but status is less reliable.
UART_VID = 0x303A
UART_PID = 0x1001
# Speed replies immediately. Homing may not send ok until $h finishes, so keep
# the SDK default for motion and only shorten the speed handshake.
OK_TIMEOUT_MS = 30000
SPEED_OK_TIMEOUT_MS = 2500
GRIPPER_OK_TIMEOUT_MS = 2000
SERVER_LOCK_PATH = '/tmp/wlkata_miromax_server.lock'


class ExclusiveFileLock:
    """Hold one lock file so only one MiroMax server publishes /joint_states."""

    def __init__(self, path: str, busy_message: str):
        self.path = path
        self.busy_message = busy_message
        self._fd = None

    def acquire(self) -> None:
        if self._fd is not None:
            return
        fd = os.open(self.path, os.O_CREAT | os.O_RDWR, 0o644)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            os.close(fd)
            raise RuntimeError(self.busy_message) from exc
        os.ftruncate(fd, 0)
        os.write(fd, f'{os.getpid()}\n'.encode())
        self._fd = fd

    def release(self) -> None:
        if self._fd is None:
            return
        try:
            fcntl.flock(self._fd, fcntl.LOCK_UN)
        except Exception:
            pass
        try:
            os.close(self._fd)
        except Exception:
            pass
        self._fd = None


def list_miromax_uart_ports():
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    found = []
    for port in list_ports.comports():
        vid = getattr(port, 'vid', None)
        pid = getattr(port, 'pid', None)
        if vid == UART_VID and pid == UART_PID:
            found.append(port.device)
    return found


def resolve_serial_port(requested: str) -> str:
    requested = str(requested or '').strip()
    uart_ports = list_miromax_uart_ports()
    if uart_ports:
        if requested and requested in uart_ports:
            return requested
        return uart_ports[0]
    if requested and requested.lower() != 'auto' and os.path.exists(requested):
        return requested
    raise FileNotFoundError(
        'MiroMax UART 303A:1001 not found. Check USB passthrough and '
        'ls -l /dev/serial/by-id/')


def _import_sdk():
    try:
        from wlkatapython import MiroMax, Uart
        from wlkatapython.exceptions import ProtocolError
    except ImportError as exc:
        raise ImportError(
            'wlkatapython 1.0.0 is required for real-robot mode. '
            'Install SDK 1.0.0, for example:\n'
            '  pip3 install -e /path/to/Wlkatapython-SDK/wlkatapython'
        ) from exc
    return MiroMax, Uart, ProtocolError


class MiroMaxHardware:
    """Thin wrapper so the ROS server talks to MiroMax through the SDK."""

    _BLOCKED_STATES = ('Alarm', 'Lock', 'Locked')

    def __init__(
            self,
            port: str,
            baud_rate: int,
            timeout: float,
            idle_timeout_s: float,
            debug: bool = False):
        MiroMax, Uart, ProtocolError = _import_sdk()
        self._protocol_error = ProtocolError
        self.requested_port = port
        self.port = resolve_serial_port(port)
        self.baud_rate = baud_rate
        self.timeout = timeout
        self.idle_timeout_s = max(float(idle_timeout_s), 1.0)
        self._lock_fd = None
        self._io_lock = threading.RLock()
        self._robot = MiroMax(
            transport=Uart(timeout=timeout),
            wait_idle=False,
            debug=debug,
            idle_timeout_ms=int(self.idle_timeout_s * 1000),
            ok_timeout_ms=OK_TIMEOUT_MS,
        )

    def open(self) -> None:
        with self._io_lock:
            self._acquire_port_lock()
            try:
                self._robot.connect(
                    self.port, -1, baudrate=self.baud_rate, timeout=self.timeout)
                self._robot.set_timeouts(ok_timeout_ms=OK_TIMEOUT_MS)
                self._clear_stale_unlocked()
            except Exception:
                self._release_port_lock()
                raise

    def close(self) -> None:
        with self._io_lock:
            try:
                self._robot.close()
            except Exception:
                pass
            self._release_port_lock()

    def _lock_file_path(self) -> str:
        name = os.path.basename(os.path.realpath(self.port) or self.port)
        name = name.replace('/', '_') or 'auto'
        return os.path.join('/tmp', f'wlkata_miromax_{name}.lock')

    def _acquire_port_lock(self) -> None:
        if self._lock_fd is not None:
            return
        path = self._lock_file_path()
        fd = os.open(path, os.O_CREAT | os.O_RDWR, 0o644)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            os.close(fd)
            raise RuntimeError(
                f'{self.port} is already owned by another MiroMax server. '
                'Stop the previous bringup before launching again.'
            ) from exc
        os.ftruncate(fd, 0)
        os.write(fd, f'{os.getpid()}\n'.encode())
        self._lock_fd = fd

    def _release_port_lock(self) -> None:
        if self._lock_fd is None:
            return
        try:
            fcntl.flock(self._lock_fd, fcntl.LOCK_UN)
        except Exception:
            pass
        try:
            os.close(self._lock_fd)
        except Exception:
            pass
        self._lock_fd = None

    def reconnect(self) -> str:
        self.close()
        self.port = resolve_serial_port(self.requested_port)
        self.open()
        return self.port

    def clear_stale(self) -> None:
        with self._io_lock:
            self._clear_stale_unlocked()

    def _clear_stale_unlocked(self) -> None:
        """Drop leftover UART lines. Firmware Error:9 must not abort status reads."""
        transport = getattr(self._robot, 'transport', None)
        drain = getattr(transport, 'drain_rx', None)
        if not callable(drain):
            return
        for _ in range(8):
            try:
                drain()
                return
            except self._protocol_error:
                continue
            except Exception:
                return

    def set_speed(self, feed: float) -> None:
        # MiroMax feed rate is an F value such as 4000, not a 0-100 percent.
        value = max(int(round(float(feed))), 1)
        with self._io_lock:
            self._robot.set_wait_idle(False)
            self._clear_stale_unlocked()
            self._robot.set_timeouts(ok_timeout_ms=SPEED_OK_TIMEOUT_MS)
            try:
                self._robot.speed(value)
            finally:
                self._robot.set_timeouts(ok_timeout_ms=OK_TIMEOUT_MS)

    def query_status(self) -> Optional[dict]:
        with self._io_lock:
            return self._query_status_unlocked()

    def _query_status_unlocked(self) -> Optional[dict]:
        try:
            # Periodic GUI feedback must stay short. Default SDK query retries
            # for about a second and stalls the status timer.
            line = self._robot._fetch_status_line(retries=1, timeout_ms=400)
            from wlkatapython.status import parse_status
            data = parse_status(line, include_io=False)
            if data is None:
                return None
        except Exception:
            self._clear_stale_unlocked()
            return None
        joints = [
            float(data['angle_X']),
            float(data['angle_Y']),
            float(data['angle_Z']),
            float(data['angle_A']),
            float(data['angle_B']),
            float(data['angle_C']),
        ]
        return {
            'state': str(data.get('state', '')),
            'joints_deg': joints,
            'raw': data,
        }

    @classmethod
    def motion_blocked(cls, state: str) -> bool:
        text = str(state or '')
        return any(text.startswith(name) for name in cls._BLOCKED_STATES)

    def _wait_idle(self, timeout_s: float) -> str:
        # Poll with the short status query so stop/cancel can still take the UART.
        deadline = time.time() + max(float(timeout_s), 1.0)
        last_state = ''
        while time.time() < deadline:
            status = self.query_status()
            if status is None:
                time.sleep(0.05)
                continue
            last_state = str(status.get('state', ''))
            if self.motion_blocked(last_state) or last_state.startswith('Offline'):
                raise RuntimeError(f'controller is {last_state}')
            if last_state.startswith('Idle') or last_state.startswith('Hold:0'):
                return last_state
            time.sleep(0.08)
        raise TimeoutError(
            f'Timeout waiting for Idle, last state={last_state or "unknown"}')

    def _wait_hold_or_idle(self, timeout_s: float) -> bool:
        deadline = time.time() + max(float(timeout_s), 0.5)
        while time.time() < deadline:
            status = self.query_status()
            if status is not None:
                state = str(status.get('state', ''))
                if state.startswith('Idle') or state.startswith('Hold:0'):
                    return True
            time.sleep(0.08)
        return False

    def move_joints_deg(self, joints_deg, wait: bool) -> str:
        if len(joints_deg) < 6:
            raise ValueError('need 6 joint angles')
        j1, j2, j3, j4, j5, j6 = [round(float(v), 2) for v in joints_deg[:6]]
        with self._io_lock:
            self._robot.set_wait_idle(False)
            self._clear_stale_unlocked()
            self._robot.write_angle(
                0, joint1=j1, joint2=j2, joint3=j3, joint4=j4, joint5=j5, joint6=j6)
        if wait:
            self._wait_idle(self.idle_timeout_s)
        return 'ok'

    def homing(self, mode: int, wait: bool) -> str:
        with self._io_lock:
            self._robot.set_wait_idle(False)
            self._clear_stale_unlocked()
            self._robot.homing(mode=int(mode))
        if wait:
            self._wait_idle(max(self.idle_timeout_s, 90.0))
        return 'ok'

    def zero(self, wait: bool) -> str:
        with self._io_lock:
            self._robot.set_wait_idle(False)
            self._clear_stale_unlocked()
            self._robot.zero()
        if wait:
            self._wait_idle(self.idle_timeout_s)
        return 'ok'

    def set_gripper(self, opening: float, pin: int, speed: int) -> str:
        # SDK MiroMax electric gripper: 1 open, 2 close. Only two jaw states.
        opened = float(opening) >= 0.5
        num = 1 if opened else 2
        with self._io_lock:
            self._robot.set_wait_idle(False)
            self._clear_stale_unlocked()
            self._robot.set_timeouts(ok_timeout_ms=GRIPPER_OK_TIMEOUT_MS)
            try:
                self._robot.gripper(num, pin=int(pin), speed=int(speed))
            finally:
                self._robot.set_timeouts(ok_timeout_ms=OK_TIMEOUT_MS)
        return 'open' if opened else 'close'

    def stop(self) -> str:
        # MiroMax cancel sequence: Pause (!) -> Hold:0 -> Stop (%).
        # Use short status polls so the GUI can keep refreshing, and do not
        # block 30s on the SDK default ok wait if % is late.
        with self._io_lock:
            self._clear_stale_unlocked()
            self._robot.send_msg('!')
        self._wait_hold_or_idle(5.0)
        with self._io_lock:
            self._clear_stale_unlocked()
            self._robot.send_msg('%')
            try:
                self._robot.wait_ok(2500)
            except Exception:
                self._clear_stale_unlocked()
        try:
            self._wait_idle(8.0)
        except TimeoutError:
            pass
        return 'stopped'
