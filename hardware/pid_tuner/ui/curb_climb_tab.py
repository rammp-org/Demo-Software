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
import time
from typing import List, Optional

from PyQt6.QtWidgets import (
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QGridLayout,
    QGroupBox,
    QLabel,
    QPushButton,
    QComboBox,
    QDoubleSpinBox,
    QMessageBox,
)
from PyQt6.QtCore import QTimer, pyqtSlot

from ..data.data_store import DataStore
from ..ros_bridge.luci_client import LuciClient, CURB_APPROACH_MAX_FB
from ..serial_driver.keyframe import Keyframe
from ..serial_driver.serial_handler import SerialHandler
from ..utils.curb_filters import (
    DEFAULT_FILTER,
    DEFAULT_MAX_SPREAD_IN,
    DEFAULT_OFFSET_IN,
    DEFAULT_SAMPLE_COUNT,
    FILTERS,
    MAX_SPREAD_OPTIONS_IN,
    SAMPLE_COUNT_OPTIONS,
    CurbFilterSettings,
    CurbMeasurement,
)
from ..utils.driver_modules import DRIVER_PACKAGE_DIR
from .curb_approach_button import CURB_APPROACH_HUB_VEL
from .curb_detection_indicator import CurbDetectionIndicator
from .luci_curb_height_display import ACTUAL_STALE_S, LuciCurbHeightMonitor
from .sequence_editor import SequenceEditor, ROBOT_STATE_ESTOP, SETTLE_DELAY_MS
from .theme import THEME
from .scaling import SIZES, scaled

CLIMB_SEQUENCE_PATH = DRIVER_PACKAGE_DIR.parent / "config" / "updated_curb_climb.json"
CLIMB_LABEL = "Curb climb"
STOP_DELAY_OPTIONS_S = (0.5, 0.6, 0.7, 0.8)
DEFAULT_STOP_DELAY_S = 0.6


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

        # Live readout with this tab's sample count, filter and offset
        self._height_monitor = LuciCurbHeightMonitor(
            settings=self._filter_settings(), parent=self
        )
        self._height_monitor.raw_sample.connect(self._on_raw_sample)
        self._height_monitor.updated.connect(self._on_height_updated)
        self._last_raw_time = 0.0
        self._stale_timer = QTimer(self)
        self._stale_timer.timeout.connect(self._check_actual_stale)
        self._stale_timer.start(250)
        self._height_monitor.start()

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

        root.addWidget(self._build_measurement_box())

        # 1. Measure curb and go
        measure_box = QGroupBox("1. Measure curb and move to its height")
        measure_layout = QVBoxLayout(measure_box)
        measure_row = QHBoxLayout()
        self._btn_measure = QPushButton("Measure Curb && Go")
        self._btn_measure.setToolTip(
            "Calibration position, wait for the chair to settle plus "
            f"{SETTLE_DELAY_MS / 1000:g} s, measure the curb with the settings "
            "above, FC to 90, then the curb-height pose"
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
        self._delay_input = QComboBox()
        for delay_s in STOP_DELAY_OPTIONS_S:
            self._delay_input.addItem(f"{delay_s:.1f} s", delay_s)
        self._delay_input.setCurrentIndex(
            STOP_DELAY_OPTIONS_S.index(DEFAULT_STOP_DELAY_S)
        )
        self._delay_input.setFixedWidth(scaled(80))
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

    def _build_measurement_box(self) -> QGroupBox:
        box = QGroupBox("Curb height measurement (LUCI)")
        layout = QVBoxLayout(box)

        settings_row = QHBoxLayout()
        settings_row.addWidget(QLabel("Samples:"))
        self._samples_input = QComboBox()
        for n in SAMPLE_COUNT_OPTIONS:
            self._samples_input.addItem(str(n), n)
        self._samples_input.setCurrentIndex(
            SAMPLE_COUNT_OPTIONS.index(DEFAULT_SAMPLE_COUNT)
        )
        settings_row.addWidget(self._samples_input)

        settings_row.addWidget(QLabel("Filter:"))
        self._filter_input = QComboBox()
        self._filter_input.addItems(list(FILTERS))
        self._filter_input.setCurrentText(DEFAULT_FILTER)
        settings_row.addWidget(self._filter_input)

        settings_row.addWidget(QLabel("Max spread:"))
        self._spread_input = QComboBox()
        for limit in MAX_SPREAD_OPTIONS_IN:
            self._spread_input.addItem(
                "Off" if limit is None else f"{limit:g} in", limit
            )
        self._spread_input.setCurrentIndex(
            MAX_SPREAD_OPTIONS_IN.index(DEFAULT_MAX_SPREAD_IN)
        )
        self._spread_input.setToolTip(
            "Measure Curb & Go aborts if the samples the filter used vary by "
            "more than this (max - min)"
        )
        settings_row.addWidget(self._spread_input)

        settings_row.addWidget(QLabel("Offset:"))
        self._offset_input = QDoubleSpinBox()
        self._offset_input.setRange(-6.0, 6.0)
        self._offset_input.setDecimals(2)
        self._offset_input.setSingleStep(0.05)
        self._offset_input.setSuffix(" in")
        self._offset_input.setValue(DEFAULT_OFFSET_IN)
        self._offset_input.setToolTip("Subtracted from the filtered height")
        settings_row.addWidget(self._offset_input)
        settings_row.addStretch()
        layout.addLayout(settings_row)

        for widget in (self._samples_input, self._filter_input, self._spread_input):
            widget.currentIndexChanged.connect(self._on_settings_changed)
        self._offset_input.valueChanged.connect(self._on_settings_changed)

        grid = QGridLayout()
        self._value_labels = {}
        rows = (
            ("actual", "Actual:", "Latest raw LUCI max height, unfiltered"),
            ("filtered", "Filtered:", "The selected filter over the samples"),
            (
                "offset",
                "Offset:",
                "Filtered minus the offset: the height the " "curb pose is solved for",
            ),
            (
                "spread",
                "Spread:",
                "Max - min and standard deviation of the " "samples the filter used",
            ),
        )
        for row, (key, title, tooltip) in enumerate(rows):
            name = QLabel(title)
            name.setToolTip(tooltip)
            value = QLabel("--")
            value.setToolTip(tooltip)
            value.setStyleSheet("font-weight: bold;")
            grid.addWidget(name, row, 0)
            grid.addWidget(value, row, 1)
            self._value_labels[key] = value
        grid.setColumnStretch(1, 1)
        layout.addLayout(grid)
        return box

    def _filter_settings(self) -> CurbFilterSettings:
        return CurbFilterSettings(
            num_samples=self._samples_input.currentData(),
            method=self._filter_input.currentText(),
            max_spread_in=self._spread_input.currentData(),
            offset_in=self._offset_input.value(),
        )

    def _on_settings_changed(self, *_):
        self._height_monitor.set_settings(self._filter_settings())
        for key in ("filtered", "offset", "spread"):
            self._set_value(key, "updating…", THEME.overlay0)

    def _set_value(self, key: str, text: str, color: str = ""):
        label = self._value_labels[key]
        label.setText(text)
        label.setStyleSheet(f"color: {color or THEME.text}; font-weight: bold;")

    @pyqtSlot(float)
    def _on_raw_sample(self, height_in: float):
        self._last_raw_time = time.monotonic()
        self._set_value("actual", f"{height_in:.2f} in")

    def _check_actual_stale(self):
        if time.monotonic() - self._last_raw_time > ACTUAL_STALE_S:
            self._set_value("actual", "--", THEME.overlay0)

    @pyqtSlot(object)
    def _on_height_updated(self, result):
        if not isinstance(result, CurbMeasurement):
            for key in ("filtered", "offset", "spread"):
                self._set_value(key, "--", THEME.overlay0)
            self._set_value("filtered", "No curb detected", THEME.overlay0)
            self._value_labels["filtered"].setToolTip(str(result))
            return
        s = result.settings
        self._value_labels["filtered"].setToolTip(
            "The selected filter over the samples"
        )
        self._set_value(
            "filtered",
            f"{result.filtered_in:.2f} in  ({s.method.lower()} of {len(result.samples)})",
            THEME.green,
        )
        self._set_value(
            "offset",
            f"{result.height_in:.2f} in  (filtered - {s.offset_in:g} in)",
            THEME.green,
        )
        limit = "" if s.max_spread_in is None else f" / {s.max_spread_in:g} in max"
        self._set_value(
            "spread",
            f"{result.spread_in:.2f} in{limit}  (std {result.std_in:.2f} in)",
            THEME.green if result.spread_ok else THEME.red,
        )

    def shutdown(self):
        self._height_monitor.stop()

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
        if self._editor.start_curb_traverse(self._filter_settings()):
            self._measuring = True
            self._set_measure_status("Running… (see the Sequences tab)", THEME.yellow)
            self._refresh()

    @pyqtSlot(bool, str)
    def _on_traverse_finished(self, success: bool, message: str):
        self._measuring = False
        if success:
            self._set_measure_status(f"Done: {message}", THEME.green)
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
        delay_ms = int(round(self._delay_input.currentData() * 1000))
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
