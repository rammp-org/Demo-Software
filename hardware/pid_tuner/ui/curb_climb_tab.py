"""
Curb climb tab: simulates the ascend in MEBot_control_node's curb traverse.

1. Measure Curb & Go   the Sequences tab's curb traverse setup
2. Approach            drive forward with the chair's own joystick (forward
                       capped, left/right off, front-caster hubs spinning)
                       until the FC load cell detects the curb, then wait the
                       stop delay
3. Climb               stop the hubs, take joystick control away and auto-run
                       updated_curb_climb.json to the end

An ESTOP stops it at once.  After an ESTOP nothing is sent to the Teensy:
the firmware accepts B1:0 during ESTOP and it would clear the ESTOP.
"""

import json
from typing import List, Optional

from PyQt6.QtWidgets import (
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QGroupBox,
    QLabel,
    QPushButton,
    QDoubleSpinBox,
    QMessageBox,
)
from PyQt6.QtCore import QTimer, pyqtSlot

from ..data.data_store import DataStore
from ..ros_bridge.luci_client import LuciClient, CURB_APPROACH_MAX_FB
from ..serial_driver.keyframe import Keyframe
from ..serial_driver.serial_handler import SerialHandler
from ..utils.driver_modules import DRIVER_PACKAGE_DIR
from .curb_approach_button import (
    CURB_APPROACH_HUB_VEL,
    CURB_APPROACH_DEFAULT_STOP_DELAY_S,
    CURB_APPROACH_MAX_STOP_DELAY_S,
)
from .curb_detection_indicator import CurbDetectionIndicator
from .sequence_editor import SequenceEditor, ROBOT_STATE_ESTOP
from .theme import THEME
from .scaling import SIZES, scaled

CLIMB_SEQUENCE_PATH = DRIVER_PACKAGE_DIR.parent / "config" / "updated_curb_climb.json"
CLIMB_LABEL = "Curb climb"


def _load_climb_keyframes() -> List[Keyframe]:
    with open(CLIMB_SEQUENCE_PATH, "r") as f:
        data = json.load(f)
    keyframes_data = data.get("keyframes", data if isinstance(data, list) else [])
    if not keyframes_data:
        raise ValueError("no keyframes in the file")
    return [Keyframe.from_dict(d) for d in keyframes_data]


def _button_style(color: str, hover: str) -> str:
    return f"""
        QPushButton {{
            background-color: {color};
            color: {THEME.crust};
            border-radius: 4px;
            padding: 6px 14px;
            font-weight: bold;
            font-size: {SIZES["font_normal"]}pt;
        }}
        QPushButton:hover {{ background-color: {hover}; }}
        QPushButton:disabled {{ background-color: {THEME.surface1}; color: {THEME.overlay0}; }}
    """


class CurbClimbTab(QWidget):
    def __init__(
        self,
        data_store: DataStore,
        serial_handler: SerialHandler,
        luci_client: LuciClient,
        curb_indicator: CurbDetectionIndicator,
        sequence_editor: SequenceEditor,
        curb_approach_control: Optional[QWidget] = None,
        parent=None,
    ):
        super().__init__(parent)
        self._data_store = data_store
        self._serial_handler = serial_handler
        self._luci = luci_client
        self._indicator = curb_indicator
        self._editor = sequence_editor
        self._approach_control = curb_approach_control

        # None, "approach", "stopping" (stop delay) or "climb"
        self._phase: Optional[str] = None
        self._keyframes: List[Keyframe] = []
        self._hubs_spinning = False
        self._measuring = False

        self._stop_timer = QTimer(self)
        self._stop_timer.setSingleShot(True)
        self._stop_timer.timeout.connect(self._begin_climb)

        self._setup_ui()

        self._editor.curb_traverse_finished.connect(self._on_traverse_finished)
        self._editor.run_finished.connect(self._on_run_finished)
        self._indicator.detection_changed.connect(self._on_detection_changed)
        self._data_store.state_changed.connect(self._on_robot_state_changed)
        self._luci.connected_changed.connect(self._on_luci_connected)
        self._serial_handler.connection_changed.connect(self._on_serial_connected)
        self._refresh()

    # ------------------------------------------------------------------ #
    #  UI                                                                   #
    # ------------------------------------------------------------------ #

    def _setup_ui(self):
        root = QVBoxLayout(self)
        root.setSpacing(SIZES["spacing_medium"])
        root.setContentsMargins(
            SIZES["margin_small"],
            SIZES["margin_small"],
            SIZES["margin_small"],
            SIZES["margin_small"],
        )

        intro = QLabel(
            "Simulates the curb ascend of the control node. Needs the robot and "
            "LUCI connected. ESTOP stops it at any point."
        )
        intro.setWordWrap(True)
        intro.setStyleSheet(f"color: {THEME.subtext1};")
        root.addWidget(intro)

        # 1. Measure curb and go
        measure_box = QGroupBox("1. Measure curb and move to its height")
        measure_layout = QVBoxLayout(measure_box)
        measure_row = QHBoxLayout()
        self._btn_measure = QPushButton("Measure Curb && Go")
        self._btn_measure.setToolTip(
            "Same as the Sequences tab: calibration position, measure the curb "
            "with LUCI, FC to 90, then the curb-height pose"
        )
        self._btn_measure.setStyleSheet(_button_style(THEME.teal, THEME.green))
        self._btn_measure.clicked.connect(self._on_measure)
        measure_row.addWidget(self._btn_measure)
        measure_row.addStretch()
        measure_layout.addLayout(measure_row)
        self._measure_status = QLabel("Not run yet")
        self._measure_status.setWordWrap(True)
        measure_layout.addWidget(self._measure_status)
        root.addWidget(measure_box)

        # 2 + 3. Approach and climb
        climb_box = QGroupBox("2. Approach the curb, 3. Climb")
        climb_layout = QVBoxLayout(climb_box)
        steps = QLabel(
            "Drive forward with the chair's own joystick (forward capped at "
            f"{CURB_APPROACH_MAX_FB}, left/right off, front-caster hubs at "
            f"{CURB_APPROACH_HUB_VEL} turns/s). When the FC load cell detects "
            "the curb and the stop delay has passed, the hubs stop, joystick "
            f"control is taken away and {CLIMB_SEQUENCE_PATH.name} runs to the end."
        )
        steps.setWordWrap(True)
        steps.setStyleSheet(f"color: {THEME.subtext0};")
        climb_layout.addWidget(steps)

        climb_row = QHBoxLayout()
        climb_row.addWidget(QLabel("Stop delay:"))
        self._delay_input = QDoubleSpinBox()
        self._delay_input.setRange(0.0, CURB_APPROACH_MAX_STOP_DELAY_S)
        self._delay_input.setDecimals(1)
        self._delay_input.setSingleStep(0.1)
        self._delay_input.setSuffix(" s")
        self._delay_input.setValue(CURB_APPROACH_DEFAULT_STOP_DELAY_S)
        self._delay_input.setFixedWidth(scaled(70))
        self._delay_input.setToolTip(
            "Seconds to keep driving after the curb is detected before the "
            "climb starts (the ROS node uses 0.5)"
        )
        climb_row.addWidget(self._delay_input)
        self._btn_climb = QPushButton()
        self._btn_climb.clicked.connect(self._on_climb_clicked)
        climb_row.addWidget(self._btn_climb)
        climb_row.addStretch()
        climb_layout.addLayout(climb_row)

        self._climb_status = QLabel()
        self._climb_status.setWordWrap(True)
        climb_layout.addWidget(self._climb_status)
        root.addWidget(climb_box)

        root.addStretch()
        self._set_climb_status("Ready")

    def _set_climb_status(self, text: str, color: str = ""):
        self._climb_status.setText(text)
        self._climb_status.setStyleSheet(
            f"color: {color or THEME.subtext1}; font-weight: bold;"
        )

    def _set_measure_status(self, text: str, color: str = ""):
        self._measure_status.setText(text)
        self._measure_status.setStyleSheet(
            f"color: {color or THEME.subtext1}; font-weight: bold;"
        )

    def _refresh(self):
        running = self._phase is not None
        self._btn_measure.setEnabled(not running and not self._measuring)
        if running:
            self._btn_climb.setText("Abort Curb Climb")
            self._btn_climb.setStyleSheet(_button_style(THEME.red, THEME.maroon))
        else:
            self._btn_climb.setText("Start Curb Climb")
            self._btn_climb.setStyleSheet(_button_style(THEME.blue, THEME.sapphire))
        self._btn_climb.setEnabled(running or not self._measuring)
        if self._approach_control is not None:
            # the top-bar curb approach would fight this one over LUCI
            self._approach_control.setEnabled(not running)

    # ------------------------------------------------------------------ #
    #  1. Measure curb and go                                               #
    # ------------------------------------------------------------------ #

    def _on_measure(self):
        if self._editor.start_curb_traverse():
            self._measuring = True
            self._set_measure_status("Running… (see the Sequences tab)", THEME.yellow)
            self._refresh()

    @pyqtSlot(bool, str)
    def _on_traverse_finished(self, success: bool, message: str):
        self._measuring = False
        if success:
            self._set_measure_status(f"Done: {message} curb", THEME.green)
        else:
            self._set_measure_status(f"Stopped: {message}", THEME.red)
        self._refresh()

    # ------------------------------------------------------------------ #
    #  2 + 3. Approach and climb                                            #
    # ------------------------------------------------------------------ #

    def _on_climb_clicked(self):
        if self._phase is not None:
            self._abort("canceled")
        else:
            self._start()

    def _start(self):
        title = "Curb Climb"
        if not self._serial_handler.is_connected:
            QMessageBox.warning(self, title, "Connect to the robot first.")
            return
        if not self._luci.is_connected:
            QMessageBox.warning(
                self,
                title,
                "Connect LUCI in the drive panel first: the climb stops the "
                "chair and drives the sequence through LUCI.",
            )
            return
        if self._data_store.current_state == ROBOT_STATE_ESTOP:
            QMessageBox.warning(self, title, "Clear the ESTOP first.")
            return
        if self._luci.curb_approach:
            QMessageBox.warning(
                self, title, "Turn off Curb Approach in the top bar first."
            )
            return
        if self._editor.is_busy():
            QMessageBox.information(
                self, title, "Wait for the current upload or step to finish."
            )
            return
        try:
            self._keyframes = _load_climb_keyframes()
        except Exception as e:
            QMessageBox.critical(
                self, title, f"Could not load {CLIMB_SEQUENCE_PATH}:\n{e}"
            )
            return
        if not self._editor.confirm_replace_sequence(title):
            return

        self._phase = "approach"
        self._luci.start_physical_joystick()
        self._luci.set_curb_approach(True)
        self._set_hub_velocity(CURB_APPROACH_HUB_VEL)
        self._indicator.rezero()
        self._set_climb_status(
            "Approach: drive forward with the chair's joystick until the front "
            "caster hits the curb…",
            THEME.yellow,
        )
        self._refresh()

    @pyqtSlot(bool)
    def _on_detection_changed(self, detected: bool):
        # Like the node, a detection commits to climbing: the load cell
        # dropping back during the delay does not cancel it.
        if not detected or self._phase != "approach":
            return
        delay_ms = int(round(self._delay_input.value() * 1000))
        if delay_ms <= 0:
            self._begin_climb()
            return
        self._phase = "stopping"
        self._stop_timer.start(delay_ms)
        self._set_climb_status(
            f"Curb detected — climbing in {delay_ms / 1000:g} s…", THEME.peach
        )

    @pyqtSlot()
    def _begin_climb(self):
        if self._phase not in ("approach", "stopping"):
            return
        self._stop_timer.stop()
        self._set_hub_velocity(0.0)
        # user_control_enabled = False in the node: only the sequence drives
        self._luci.set_user_input_blocked(True)
        self._luci.set_curb_approach(False)
        self._phase = "climb"
        self._set_climb_status(
            f"Climbing: running {CLIMB_SEQUENCE_PATH.name}… (ESTOP to stop)",
            THEME.yellow,
        )
        self._refresh()
        self._editor.run_keyframes(self._keyframes, CLIMB_LABEL)

    @pyqtSlot(bool, str)
    def _on_run_finished(self, success: bool, message: str):
        if self._phase != "climb":
            return
        if success:
            self._phase = None
            self._editor.exit_sequence()  # the node leaves sequence mode too
            self._restore(send_serial=False)
            self._set_climb_status(f"Climb done: {message}", THEME.green)
        elif message == "ESTOP":
            self._on_robot_state_changed(ROBOT_STATE_ESTOP)
        else:
            self._phase = None
            self._restore(send_serial=True)
            self._set_climb_status(f"Climb stopped: {message}", THEME.red)

    def _abort(self, reason: str):
        """Stop from the GUI (not an ESTOP): leave sequence mode if climbing."""
        climbing = self._phase == "climb"
        self._phase = None
        if climbing and self._serial_handler.is_connected:
            self._editor.exit_sequence()
        self._restore(send_serial=True)
        self._set_climb_status(f"Curb climb stopped: {reason}", THEME.red)

    @pyqtSlot(int)
    def _on_robot_state_changed(self, state: int):
        if state != ROBOT_STATE_ESTOP or self._phase is None:
            return
        self._phase = None
        self._restore(send_serial=False)
        self._set_climb_status("ESTOP — curb climb stopped", THEME.red)

    @pyqtSlot(bool)
    def _on_luci_connected(self, connected: bool):
        if not connected and self._phase is not None:
            self._abort("LUCI disconnected")

    @pyqtSlot(bool)
    def _on_serial_connected(self, connected: bool):
        if not connected and self._phase is not None:
            self._phase = None
            self._restore(send_serial=False)
            self._set_climb_status("Curb climb stopped: robot disconnected", THEME.red)

    def _restore(self, send_serial: bool):
        """Give driving back to the user as before the climb started."""
        self._phase = None
        self._stop_timer.stop()
        self._luci.set_user_input_blocked(False)
        self._luci.set_curb_approach(False)
        self._luci.stop_physical_joystick()
        self._luci.stop()
        if self._hubs_spinning and send_serial:
            self._set_hub_velocity(0.0)
        self._hubs_spinning = False
        self._refresh()

    def _set_hub_velocity(self, velocity: float):
        # The handler queues commands while disconnected and flushes them on
        # the next connect, so only send while the port is open.
        if self._serial_handler.is_connected:
            self._serial_handler.set_hub_motor_velocity(velocity)
            self._hubs_spinning = velocity != 0.0
