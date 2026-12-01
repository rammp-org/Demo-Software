"""
Curb approach toggle.

Simulates the approach part of MEBot_control_node.curb_traverse_action_callback
(ascend) without running any keyframes:

    on      front-caster hubs spin (s:0.2000), user speed capped
            (forward_back <= 15), left/right disabled, and the curb-detection
            baseline is re-zeroed (the node's init_val)
    curb    once the indicator detects a curb, the hubs stop (s:0.000) and all
            drive input is ignored with the wheels held stopped
            (user_control_enabled = False)
    off     hubs stopped and everything returns to normal driving

Drive limits only affect what LuciClient publishes; the hub commands are the
only thing sent to the Teensy.
"""

from PyQt6.QtWidgets import QPushButton
from PyQt6.QtCore import pyqtSlot

from ..ros_bridge.luci_client import LuciClient, CURB_APPROACH_MAX_FB
from ..serial_driver.serial_handler import SerialHandler
from .curb_detection_indicator import CurbDetectionIndicator
from .theme import THEME
from .scaling import SIZES

# Same front-caster hub velocity as the ascend approach in MEBot_control_node
CURB_APPROACH_HUB_VEL = 0.2  # turns/s


class CurbApproachButton(QPushButton):
    def __init__(
        self,
        luci_client: LuciClient,
        curb_indicator: CurbDetectionIndicator,
        serial_handler: SerialHandler,
        parent=None,
    ):
        super().__init__(parent)
        self._luci = luci_client
        self._indicator = curb_indicator
        self._serial_handler = serial_handler

        self.setCheckable(True)
        self.setToolTip(
            f"Spin the front-caster hubs at {CURB_APPROACH_HUB_VEL} turns/s, cap "
            f"forward speed at {CURB_APPROACH_MAX_FB} and disable left/right; stop "
            "the hubs and wheels once a curb is detected. Click again to exit. "
            "Needs LUCI connected."
        )
        self.toggled.connect(self._on_toggled)
        self._indicator.detection_changed.connect(self._on_detection_changed)
        self._luci.connected_changed.connect(self._on_luci_connected)

        self.setEnabled(self._luci.is_connected)
        self._refresh()

    @pyqtSlot(bool)
    def _on_toggled(self, checked: bool):
        self._luci.set_curb_approach(checked)
        self._set_hub_velocity(CURB_APPROACH_HUB_VEL if checked else 0.0)
        if checked:
            self._indicator.rezero()
        self._refresh()

    @pyqtSlot(bool)
    def _on_detection_changed(self, detected: bool):
        if detected and self.isChecked() and not self._luci.curb_hold:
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
