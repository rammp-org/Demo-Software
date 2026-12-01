"""
Curb approach toggle.

Simulates the approach part of MEBot_control_node.curb_traverse_action_callback
(ascend) without running any keyframes:

    on      front-caster hubs spin (s:0.2000), user speed capped
            (forward_back <= 15), left/right disabled, and the curb-detection
            baseline is re-zeroed (the node's init_val)
    curb    once the indicator detects a curb and the stop delay has passed
            (the node's time.sleep(0.5)), the hubs stop (s:0.000) and all
            drive input is ignored with the wheels held stopped
            (user_control_enabled = False)
    off     hubs stopped and everything returns to normal driving

Drive limits only affect what LuciClient publishes; the hub commands are the
only thing sent to the Teensy.
"""

from PyQt6.QtWidgets import QWidget, QHBoxLayout, QLabel, QPushButton, QDoubleSpinBox
from PyQt6.QtCore import pyqtSlot, QTimer

from ..ros_bridge.luci_client import LuciClient, CURB_APPROACH_MAX_FB
from ..serial_driver.serial_handler import SerialHandler
from .curb_detection_indicator import CurbDetectionIndicator
from .theme import THEME
from .scaling import SIZES, scaled

# Same front-caster hub velocity as the ascend approach in MEBot_control_node
CURB_APPROACH_HUB_VEL = 0.2  # turns/s
CURB_APPROACH_DEFAULT_STOP_DELAY_S = 0.0  # the ROS node waits 0.5 s
CURB_APPROACH_MAX_STOP_DELAY_S = 10.0


class CurbApproachControl(QWidget):
    """Stop-delay input plus the curb approach toggle, for the top bar."""

    def __init__(
        self,
        luci_client: LuciClient,
        curb_indicator: CurbDetectionIndicator,
        serial_handler: SerialHandler,
        parent=None,
    ):
        super().__init__(parent)
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(SIZES["spacing_small"])

        layout.addWidget(QLabel("Stop delay:"))
        self._delay_input = QDoubleSpinBox()
        self._delay_input.setRange(0.0, CURB_APPROACH_MAX_STOP_DELAY_S)
        self._delay_input.setDecimals(1)
        self._delay_input.setSingleStep(0.1)
        self._delay_input.setSuffix(" s")
        self._delay_input.setValue(CURB_APPROACH_DEFAULT_STOP_DELAY_S)
        self._delay_input.setFixedWidth(scaled(70))
        self._delay_input.setToolTip(
            "Seconds to keep driving after a curb is detected before the hubs "
            "stop and joystick control is removed (the ROS node uses 0.5)"
        )
        layout.addWidget(self._delay_input)

        self.button = CurbApproachButton(
            luci_client, curb_indicator, serial_handler, self._delay_input
        )
        layout.addWidget(self.button)


class CurbApproachButton(QPushButton):
    def __init__(
        self,
        luci_client: LuciClient,
        curb_indicator: CurbDetectionIndicator,
        serial_handler: SerialHandler,
        delay_input: QDoubleSpinBox,
        parent=None,
    ):
        super().__init__(parent)
        self._luci = luci_client
        self._indicator = curb_indicator
        self._serial_handler = serial_handler
        self._delay_input = delay_input

        # Counts down the stop delay after a curb is detected
        self._stop_timer = QTimer(self)
        self._stop_timer.setSingleShot(True)
        self._stop_timer.timeout.connect(self._stop_for_curb)

        self.setCheckable(True)
        self.setToolTip(
            f"Spin the front-caster hubs at {CURB_APPROACH_HUB_VEL} turns/s, cap "
            f"forward speed at {CURB_APPROACH_MAX_FB} and disable left/right; stop "
            "the hubs and wheels once a curb is detected and the stop delay has "
            "passed. Click again to exit. Needs LUCI connected."
        )
        self.toggled.connect(self._on_toggled)
        self._indicator.detection_changed.connect(self._on_detection_changed)
        self._luci.connected_changed.connect(self._on_luci_connected)

        self.setEnabled(self._luci.is_connected)
        self._refresh()

    @pyqtSlot(bool)
    def _on_toggled(self, checked: bool):
        self._stop_timer.stop()
        self._luci.set_curb_approach(checked)
        self._set_hub_velocity(CURB_APPROACH_HUB_VEL if checked else 0.0)
        if checked:
            self._indicator.rezero()
        self._refresh()

    @pyqtSlot(bool)
    def _on_detection_changed(self, detected: bool):
        # Like the node, a detection commits to stopping: the load cell
        # dropping back during the delay does not cancel it, only exiting does.
        if (
            not detected
            or not self.isChecked()
            or self._luci.curb_hold
            or self._stop_timer.isActive()
        ):
            return
        delay_ms = int(round(self._delay_input.value() * 1000))
        if delay_ms <= 0:
            self._stop_for_curb()
        else:
            self._stop_timer.start(delay_ms)
            self._refresh()

    @pyqtSlot()
    def _stop_for_curb(self):
        if not self.isChecked():
            return
        self._set_hub_velocity(0.0)
        self._luci.hold_for_curb()
        self._refresh()

    def _set_hub_velocity(self, velocity: float):
        # The handler queues commands while disconnected and flushes them on
        # the next connect, so only send while the port is open.
        if self._serial_handler.is_connected:
            self._serial_handler.set_hub_motor_velocity(velocity)

    @pyqtSlot(bool)
    def _on_luci_connected(self, connected: bool):
        if not connected:
            self.setChecked(False)
        self.setEnabled(connected)

    def _refresh(self):
        if not self.isChecked():
            text, color = "Curb Approach", THEME.blue
        elif self._luci.curb_hold:
            text, color = "Curb detected — wheels stopped (click to exit)", THEME.red
        elif self._stop_timer.isActive():
            delay_s = self._stop_timer.interval() / 1000.0
            text = f"Curb detected — stopping in {delay_s:g} s (click to exit)"
            color = THEME.peach
        else:
            text, color = "Exit Curb Approach", THEME.yellow
        self.setText(text)
        self.setStyleSheet(f"""
            QPushButton {{
                background-color: {color};
                color: {THEME.crust};
                border-radius: 4px;
                padding: 4px 10px;
                font-weight: bold;
                font-size: {SIZES["font_normal"]}pt;
            }}
            QPushButton:disabled {{ background-color: {THEME.surface1}; color: {THEME.overlay0}; }}
        """)
