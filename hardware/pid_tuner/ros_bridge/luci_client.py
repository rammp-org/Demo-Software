from __future__ import annotations

from typing import Optional

from PyQt6.QtCore import QObject, QTimer, pyqtSignal, pyqtSlot, Qt

try:
    import roslibpy
except ImportError:
    roslibpy = None

JS_FRONT = 0
JS_FRONT_LEFT = 1
JS_FRONT_RIGHT = 2
JS_LEFT = 3
JS_RIGHT = 4
JS_BACK_LEFT = 5
JS_BACK_RIGHT = 6
JS_BACK = 7
JS_ORIGIN = 8

INPUT_REMOTE = 1

JOYSTICK_TOPIC = "luci/remote_joystick"
JOYSTICK_MSG_TYPE = "luci_messages/msg/LuciJoystick"
SET_AUTO_SERVICE = "/luci/set_auto_remote_input"
REMOVE_AUTO_SERVICE = "/luci/remove_auto_remote_input"
# Physical joystick passthrough, as MEBot_control_node does it: in shared mode
# the chair's own joystick is read here and republished on the remote topic
SET_SHARED_SERVICE = "/luci/set_shared_remote_input"
REMOVE_SHARED_SERVICE = "/luci/remove_shared_remote_input"
USER_JOYSTICK_TOPIC = "/luci/joystick_position"

# Curb approach: same cap as MEBot_control_node._send_joystick while
# cap_user_speed is set (forward_back = min(user_fb, 15), left_right = 0)
CURB_APPROACH_MAX_FB = 15


def _compute_zone(fb: int, lr: int) -> int:
    if fb == 0 and lr == 0:
        return JS_ORIGIN
    if fb > 0 and lr == 0:
        return JS_FRONT
    if fb < 0 and lr == 0:
        return JS_BACK
    if fb == 0 and lr > 0:
        return JS_RIGHT
    if fb == 0 and lr < 0:
        return JS_LEFT
    if fb > 0 and lr > 0:
        return JS_FRONT_RIGHT
    if fb > 0 and lr < 0:
        return JS_FRONT_LEFT
    if fb < 0 and lr > 0:
        return JS_BACK_RIGHT
    return JS_BACK_LEFT


class LuciClient(QObject):
    connected_changed = pyqtSignal(bool)
    error_occurred = pyqtSignal(str)
    _ready_from_thread = pyqtSignal()
    _gamepad_drive_requested = pyqtSignal(int, int)
    _stop_drive_requested = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self._ros: Optional[roslibpy.Ros] = None
        self._topic: Optional[roslibpy.Topic] = None
        self._connected = False
        self._auto_input_enabled = False

        self._heartbeat_timer = QTimer(self)
        self._heartbeat_timer.setInterval(5)
        self._heartbeat_timer.timeout.connect(self._send_heartbeat)
        self._ready_from_thread.connect(self._finish_connect)
        self._gamepad_drive_requested.connect(
            self._apply_gamepad_drive, Qt.ConnectionType.QueuedConnection
        )
        self._stop_drive_requested.connect(
            self._apply_stop_drive, Qt.ConnectionType.QueuedConnection
        )
        self._fb = 0  # D-pad
        self._lr = 0
        self._gamepad_fb = 0
        self._gamepad_lr = 0
        self._seq_fb = 0  # drive PID output from telemetry during sequences
        self._seq_lr = 0
        self._carriage_return_direction = 0
        self._curb_approach = False
        self._curb_hold = False
        self._physical = False
        self._physical_topic = None
        self._physical_fb = 0
        self._physical_lr = 0
        self._user_input_blocked = False

    def set_sequence_drive(self, forward_back: int, left_right: int) -> None:
        """Drive requested by the running sequence (telemetry drive PWM)."""
        self._seq_fb = max(-100, min(100, forward_back))
        self._seq_lr = max(-100, min(100, left_right))

    @property
    def user_input_blocked(self) -> bool:
        return self._user_input_blocked

    def set_user_input_blocked(self, blocked: bool) -> None:
        """Ignore the D-pad, gamepad and physical joystick; only the sequence drives."""
        self._user_input_blocked = bool(blocked)

    @property
    def physical_joystick(self) -> bool:
        return self._physical

    def start_physical_joystick(self) -> None:
        """Drive from the chair's own joystick, still through the limits here."""
        if self._physical or not self._connected:
            return
        self._physical = True
        self._physical_fb = self._physical_lr = 0
        self._call_service(REMOVE_AUTO_SERVICE)
        self._call_service(SET_SHARED_SERVICE)
        self._physical_topic = roslibpy.Topic(
            self._ros, USER_JOYSTICK_TOPIC, JOYSTICK_MSG_TYPE
        )
        self._physical_topic.subscribe(self._on_physical_joystick)

    def stop_physical_joystick(self) -> None:
        """Back to GUI-only driving (auto remote input), as after connecting."""
        if not self._physical:
            return
        self._physical = False
        self._physical_fb = self._physical_lr = 0
        if self._physical_topic is not None:
            try:
                self._physical_topic.unsubscribe()
            except Exception:
                pass
            self._physical_topic = None
        self._call_service(REMOVE_SHARED_SERVICE)
        self._call_service(SET_AUTO_SERVICE)

    def _on_physical_joystick(self, msg) -> None:
        # roslibpy thread; plain int assignments are read by the heartbeat
        self._physical_fb = int(msg.get("forward_back", 0))
        self._physical_lr = int(msg.get("left_right", 0))

    def _call_service(self, name: str) -> None:
        if not self._ros or not self._ros.is_connected:
            return
        svc = roslibpy.Service(self._ros, name, "std_srvs/srv/Empty")
        svc.call(
            roslibpy.ServiceRequest(),
            callback=lambda _: None,
            errback=self._on_service_error,
        )

    @property
    def curb_approach(self) -> bool:
        return self._curb_approach

    @property
    def curb_hold(self) -> bool:
        """True once a curb was detected during curb approach: wheels stopped."""
        return self._curb_hold

    def set_curb_approach(self, enabled: bool) -> None:
        """Cap forward speed and disable left/right; False restores normal driving."""
        self._curb_approach = bool(enabled)
        self._curb_hold = False

    def hold_for_curb(self) -> None:
        """Ignore all drive input and stop the wheels until curb approach ends."""
        if self._curb_approach:
            self._curb_hold = True

    @property
    def carriage_return_direction(self) -> int:
        """LUCI forward_back from sequence keyframe (0 = inactive)."""
        return self._carriage_return_direction

    def set_carriage_return_direction(self, value: int) -> None:
        """Set sequence carriage return; non-zero takes priority over set_drive() in publish."""
        self._carriage_return_direction = int(value)

    def request_gamepad_drive(self, fb: int, lr: int) -> None:
        """Thread-safe entry for /joy (ROS thread) and other non-Qt callers."""
        self._gamepad_drive_requested.emit(int(fb), int(lr))

    def request_stop_drive(self) -> None:
        """Thread-safe: zero telemetry/gamepad/carriage LUCI drive and publish now."""
        self._stop_drive_requested.emit()

    @pyqtSlot(int, int)
    def _apply_gamepad_drive(self, fb: int, lr: int) -> None:
        self.set_gamepad_drive(fb, lr)

    def set_gamepad_drive(self, fb: int, lr: int):
        self._gamepad_fb = max(-100, min(100, fb))
        self._gamepad_lr = max(-100, min(100, lr))

    @property
    def is_connected(self) -> bool:
        return self._connected

    @property
    def available(self) -> bool:
        return roslibpy is not None

    def connect(self, host: str, port: int = 9090):
        if not self.available:
            self.error_occurred.emit(
                "roslibpy not installed — run: pip install roslibpy"
            )
            return
        if self._connected:
            return

        try:
            self._ros = roslibpy.Ros(host=host, port=port)
            self._ros.on_ready(self._on_connected)
            self._ros.run()
        except Exception as e:
            self.error_occurred.emit(f"Connection failed: {e}")

    def _on_connected(self):
        self._topic = roslibpy.Topic(self._ros, JOYSTICK_TOPIC, JOYSTICK_MSG_TYPE)
        self._topic.advertise()
        self._connected = True
        self._ready_from_thread.emit()

    def _finish_connect(self):
        self.connected_changed.emit(True)
        self._enable_auto_input()
        self._heartbeat_timer.start()

    def _enable_auto_input(self):
        if not self._ros or not self._ros.is_connected:
            return
        svc = roslibpy.Service(self._ros, SET_AUTO_SERVICE, "std_srvs/srv/Empty")
        svc.call(
            roslibpy.ServiceRequest(),
            callback=self._on_auto_enabled,
            errback=self._on_service_error,
        )

    def _on_auto_enabled(self, _result):
        self._auto_input_enabled = True

    def _disable_auto_input(self):
        if not self._ros or not self._ros.is_connected:
            return
        svc = roslibpy.Service(self._ros, REMOVE_AUTO_SERVICE, "std_srvs/srv/Empty")
        svc.call(
            roslibpy.ServiceRequest(), callback=lambda _: None, errback=lambda e: None
        )
        self._auto_input_enabled = False

    def _on_service_error(self, error):
        self.error_occurred.emit(f"LUCI service error: {error}")

    def set_drive(self, forward_back: int, left_right: int):
        if self._gamepad_fb != 0 or self._gamepad_lr != 0:
            return
        self._fb = max(-100, min(100, forward_back))
        self._lr = max(-100, min(100, left_right))

    @pyqtSlot()
    def _apply_stop_drive(self) -> None:
        self.stop()

    def stop(self):
        self._gamepad_fb = 0
        self._gamepad_lr = 0
        self._fb = 0
        self._lr = 0
        self._seq_fb = 0
        self._seq_lr = 0
        self._carriage_return_direction = 0
        self._send_joystick(0, 0)

    def _send_heartbeat(self):
        self._send_joystick(self._fb, self._lr)

    def _send_joystick(self, fb: int, lr: int):
        if not self._topic or not self._connected:
            return
        try:
            if self._user_input_blocked:
                fb, lr = self._seq_fb, self._seq_lr
            elif self._physical:
                fb, lr = self._physical_fb, self._physical_lr
            elif self._gamepad_fb != 0 or self._gamepad_lr != 0:
                fb = self._gamepad_fb
                lr = self._gamepad_lr
            elif self._fb != 0 or self._lr != 0:
                fb = self._fb
                lr = self._lr
            else:
                fb, lr = self._seq_fb, self._seq_lr
            if self._carriage_return_direction != 0:
                fb = self._carriage_return_direction
                lr = 0
            if self._curb_approach:
                if self._curb_hold:
                    fb, lr = 0, 0
                else:
                    fb = min(fb, CURB_APPROACH_MAX_FB)
                    lr = 0
            self._topic.publish(
                roslibpy.Message(
                    {
                        "forward_back": fb,
                        "left_right": lr,
                        "joystick_zone": _compute_zone(fb, lr),
                        "input_source": INPUT_REMOTE,
                    }
                )
            )
        except Exception:
            pass

    def disconnect(self):
        self._heartbeat_timer.stop()
        self._carriage_return_direction = 0
        self._gamepad_fb = 0
        self._gamepad_lr = 0
        self.stop()
        if self._physical:
            self._physical = False
            if self._physical_topic is not None:
                try:
                    self._physical_topic.unsubscribe()
                except Exception:
                    pass
                self._physical_topic = None
            self._call_service(REMOVE_SHARED_SERVICE)
        if self._auto_input_enabled:
            self._disable_auto_input()
        if self._topic:
            try:
                self._topic.unadvertise()
            except Exception:
                pass
            self._topic = None
        if self._ros:
            ros = self._ros
            self._ros = None
            try:
                ros.close()
            except Exception:
                pass
            try:
                ros.terminate()
            except Exception:
                pass
        self._connected = False
        self._auto_input_enabled = False
        self._curb_approach = False
        self._curb_hold = False
        self._user_input_blocked = False
        self.connected_changed.emit(False)
