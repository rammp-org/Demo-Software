"""
Sequence / Trajectory Editor for AUTO_CURB_CLIMBING mode.

Motor order: [RC, FC, ML, MR, ML_Carriage, MR_Carriage, Drive_FB, Drive_LR,
              HubMotor_R, HubMotor_L]  (matches firmware SEQ_NUM_MOTORS)
All sequence slots use position interpolation during AUTO_CURB_CLIMBING.
"""

from __future__ import annotations

import json
import os
import threading
import time
from collections import deque
from typing import List, Optional

from PyQt6.QtWidgets import (
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QTableWidget,
    QTableWidgetItem,
    QPushButton,
    QLabel,
    QLineEdit,
    QFileDialog,
    QMessageBox,
    QHeaderView,
    QAbstractItemView,
    QFrame,
    QSpinBox,
    QCheckBox,
)
from PyQt6.QtCore import Qt, pyqtSignal, pyqtSlot, QTimer
from PyQt6.QtGui import QColor, QFont, QBrush, QDoubleValidator

from ..data.data_store import DataStore
from ..data.joint_config import get_fc_motor_sequence_names
from ..serial_driver.serial_handler import SerialHandler
from ..serial_driver.keyframe import Keyframe, NUM_MOTORS
from ..utils.curb_filters import CurbFilterSettings, CurbMeasurement, measure
from ..utils.driver_modules import DRIVER_PACKAGE_DIR, load_driver_module
from .luci_curb_height_display import LuciCurbHeightMonitor
from .theme import THEME, JOINT_COLORS
from .scaling import SIZES, scaled


MOTOR_NAMES_BASE = [
    "RC",
    "FC",
    "ML",
    "MR",
    "ML_Car",
    "MR_Car",
    "Drive_FB",
    "Drive_LR",
]

COL_LABEL = 0
COL_RC = 1
COL_FC = 2
COL_ML = 3
COL_MR = 4
COL_ML_CAR = 5
COL_MR_CAR = 6
COL_DRIVE_FB = 7
COL_DRIVE_LR = 8
COL_OD_R = 9
COL_OD_L = 10
NUM_COLS = 11

INACTIVE_TEXT = "--"

# Table layout: 4 rows per keyframe (position, duration, guard, LUCI carriage return)
ROWS_PER_KEYFRAME = 4
ROW_POSITION = 0
ROW_DURATION = 1
ROW_GUARD = 2
ROW_CARRIAGE = 3

CARRIAGE_RETURN_TOOLTIP = (
    "LUCI forward_back during this keyframe (integer). "
    "0 = inactive (no LUCI drive). Any non-zero value is sent to the wheelchair."
)

# Curb-height pose: wheel_ticks_for_curb() from the ROS driver's
# curb_height_model.py, with the base level and FC held where it is.
CURB_HEIGHT_BODY_ANGLE_DEG = 0.0
CURB_HEIGHT_MOVE_DURATION_MS = 2000
CURB_HEIGHT_LABEL_PREFIX = "Curb height"
FC_JOINT_ID = 2  # DataStore joints are 1-indexed: keyframe index 1 (FC) + 1

# Curb traverse setup: the ascend steps of
# MEBot_control_node.curb_traverse_action_callback up to the curb pose.
# Calibration position: the lower soft limits runCalibration() homes to.
# Order: RC, FC, ML, MR, ML_Carriage, MR_Carriage
CALIBRATION_POSE_TARGETS = [20.0, 20.0, 20.0, 20.0, 100.0, 100.0]
CALIBRATION_POSE_LABEL = "Calibration position"
CURB_FC_TICK = 90.0
CURB_FC_LABEL = f"FC to {CURB_FC_TICK:g}"
CURB_TRAVERSE_STEP_TIMEOUT_MS = 20000
# run_keyframes(): whole auto-run sequence; each keyframe can take its
# duration plus the firmware's 5 s settle timeout
SEQUENCE_RUN_TIMEOUT_MS = 120000
ROBOT_STATE_ESTOP = 3

# Curb traverse with filter settings (Curb Climb tab): before measuring, wait
# for the joints to reach the calibration position and stop moving (the
# Teensy reports a step done up to 50 ticks short), then SETTLE_DELAY_MS more.
# Joint order as CALIBRATION_POSE_TARGETS; carriage ticks are ~10x finer.
SETTLE_TARGET_TOL_TICKS = (10.0, 10.0, 10.0, 10.0, 100.0, 100.0)
SETTLE_STEADY_TICKS = (2.0, 2.0, 2.0, 2.0, 20.0, 20.0)
SETTLE_STEADY_WINDOW_S = 0.3
SETTLE_POLL_MS = 50
SETTLE_TIMEOUT_S = 5.0  # measure anyway after this, noting it in the status
SETTLE_DELAY_MS = 500


def _absolute_keyframe(label: str, targets: list) -> Keyframe:
    """Absolute-position keyframe; motors past the end of targets are inactive."""
    return Keyframe.from_dict(
        {
            "label": label,
            "targets": list(targets),
            "duration_ms": CURB_HEIGHT_MOVE_DURATION_MS,
        }
    )


def _is_generated(kf: Keyframe) -> bool:
    """True for keyframes the curb-height tools put in the table."""
    return kf.label in (CALIBRATION_POSE_LABEL, CURB_FC_LABEL) or kf.label.startswith(
        CURB_HEIGHT_LABEL_PREFIX
    )


class SequenceEditor(QWidget):
    """
    Keyframe sequence editor widget.

    Allows building sequences of motor position keyframes, uploading them to
    the robot (entering AUTO_CURB_CLIMBING mode), and stepping through them.
    """

    # Emitted when sequence mode should be activated on the robot
    sequence_mode_requested = pyqtSignal(bool)
    # Curb traverse: get_curb_height() result from the measuring thread
    _curb_height_measured = pyqtSignal(object)
    # (success, message): curb traverse setup ended; message is the height
    # on success, the reason otherwise
    curb_traverse_finished = pyqtSignal(bool, str)
    # (success, message): a run_keyframes() sequence ended
    run_finished = pyqtSignal(bool, str)

    def __init__(
        self,
        data_store: DataStore,
        serial_handler: SerialHandler,
        curb_monitor: Optional[LuciCurbHeightMonitor] = None,
        parent=None,
    ):
        super().__init__(parent)
        self._data_store = data_store
        self._serial_handler = serial_handler
        self._curb_monitor = curb_monitor
        self._keyframes: List[Keyframe] = []
        self._current_file: Optional[str] = None

        # Sequence execution state (mirrored from robot)
        self._robot_step: int = -1
        self._prev_robot_step: int = -1
        self._robot_total: int = 0
        self._robot_state: int = 0
        self._uploaded: bool = False

        # Upload state
        self._upload_pending: List[int] = []  # queue of keyframe indices to ACK
        self._upload_timer = QTimer(self)
        self._upload_timer.setSingleShot(True)
        self._upload_timer.timeout.connect(self._on_upload_timeout)
        # Step into keyframe 0 once the upload is ACKed (curb-height pose)
        self._start_after_upload: bool = False

        # Curb traverse: phase is None, "calibration", "measuring", "fc" or
        # "pose"; a step counts as done once it reports idle after running.
        self._traverse_phase: Optional[str] = None
        self._traverse_step_started: bool = False
        self._traverse_height_in: Optional[float] = None
        self._traverse_timer = QTimer(self)
        self._traverse_timer.setSingleShot(True)
        self._traverse_timer.timeout.connect(
            lambda: self._abort_traverse(
                f"step did not finish within {CURB_TRAVERSE_STEP_TIMEOUT_MS // 1000} s"
            )
        )
        self._curb_height_measured.connect(self._on_traverse_height_measured)
        # Filter settings for this traverse (None: the driver's defaults and
        # no settle wait), and the measurement they produced
        self._pending_traverse_settings: Optional[CurbFilterSettings] = None
        self._traverse_settings: Optional[CurbFilterSettings] = None
        self._traverse_measurement: Optional[CurbMeasurement] = None
        self._settle_history: deque = deque()
        self._settle_start = 0.0
        self._settle_note = ""
        self._settle_timer = QTimer(self)
        self._settle_timer.timeout.connect(self._check_settled)
        self._settle_delay_timer = QTimer(self)
        self._settle_delay_timer.setSingleShot(True)
        self._settle_delay_timer.timeout.connect(self._start_measuring)

        # run_keyframes(): label of the running sequence, None when idle
        self._run_label: Optional[str] = None
        self._run_started: bool = False
        self._auto_run_after_upload: bool = False
        self._run_timer = QTimer(self)
        self._run_timer.setSingleShot(True)
        self._run_timer.timeout.connect(
            lambda: self._finish_run(
                False,
                f"sequence did not finish within {SEQUENCE_RUN_TIMEOUT_MS // 1000} s",
            )
        )

        self._setup_ui()
        self._wire_signals()
        self._update_button_states()

    # ------------------------------------------------------------------ #
    #  UI construction                                                      #
    # ------------------------------------------------------------------ #

    def _setup_ui(self):
        root = QVBoxLayout(self)
        root.setSpacing(SIZES["spacing_small"])
        root.setContentsMargins(
            SIZES["margin_small"],
            SIZES["margin_small"],
            SIZES["margin_small"],
            SIZES["margin_small"],
        )

        root.addWidget(self._build_toolbar())
        root.addWidget(self._build_table(), stretch=1)
        root.addWidget(self._build_row_buttons())
        root.addWidget(self._build_step_bar())
        root.addWidget(self._build_curb_height_bar())
        root.addWidget(self._build_status_bar())

    def _build_toolbar(self) -> QFrame:
        bar = QFrame()
        bar.setStyleSheet(f"background-color: {THEME.surface0}; border-radius: 4px;")
        layout = QHBoxLayout(bar)
        layout.setContentsMargins(
            SIZES["margin_small"],
            SIZES["margin_small"],
            SIZES["margin_small"],
            SIZES["margin_small"],
        )
        layout.setSpacing(SIZES["spacing_small"])

        btn_style = f"""
            QPushButton {{
                background-color: {THEME.surface1};
                color: {THEME.text};
                border: 1px solid {THEME.surface2};
                border-radius: 4px;
                padding: 4px 10px;
                font-size: {SIZES["font_normal"]}pt;
            }}
            QPushButton:hover {{
                background-color: {THEME.surface2};
            }}
            QPushButton:pressed {{
                background-color: {THEME.surface0};
            }}
            QPushButton:disabled {{
                color: {THEME.overlay0};
            }}
        """

        self._btn_new = QPushButton("New")
        self._btn_new.setToolTip("Create a blank sequence")
        self._btn_new.setStyleSheet(btn_style)
        self._btn_new.clicked.connect(self._on_new)
        layout.addWidget(self._btn_new)

        self._btn_load = QPushButton("Load")
        self._btn_load.setToolTip("Load sequence from JSON file")
        self._btn_load.setStyleSheet(btn_style)
        self._btn_load.clicked.connect(self._on_load)
        layout.addWidget(self._btn_load)

        self._btn_save = QPushButton("Save")
        self._btn_save.setToolTip("Save sequence to JSON file")
        self._btn_save.setStyleSheet(btn_style)
        self._btn_save.clicked.connect(self._on_save)
        layout.addWidget(self._btn_save)

        self._btn_save_as = QPushButton("Save As…")
        self._btn_save_as.setToolTip("Save sequence to a new JSON file")
        self._btn_save_as.setStyleSheet(btn_style)
        self._btn_save_as.clicked.connect(self._on_save_as)
        layout.addWidget(self._btn_save_as)

        layout.addSpacing(SIZES["spacing_medium"])

        self._btn_send = QPushButton("Send to Robot")
        self._btn_send.setToolTip(
            "Enter AUTO_CURB_CLIMBING mode and upload all keyframes to the robot"
        )
        self._btn_send.setStyleSheet(f"""
            QPushButton {{
                background-color: {THEME.blue};
                color: {THEME.crust};
                border-radius: 4px;
                padding: 4px 12px;
                font-weight: bold;
                font-size: {SIZES["font_normal"]}pt;
            }}
            QPushButton:hover {{ background-color: {THEME.sapphire}; }}
            QPushButton:pressed {{ background-color: {THEME.lavender}; }}
            QPushButton:disabled {{ background-color: {THEME.surface1}; color: {THEME.overlay0}; }}
        """)
        self._btn_send.clicked.connect(self._on_send_to_robot)
        layout.addWidget(self._btn_send)

        self._btn_exit_seq = QPushButton("Exit Sequence")
        self._btn_exit_seq.setToolTip("Send B1:0 to exit AUTO_CURB_CLIMBING mode")
        self._btn_exit_seq.setStyleSheet(f"""
            QPushButton {{
                background-color: {THEME.maroon};
                color: {THEME.crust};
                border-radius: 4px;
                padding: 4px 10px;
                font-size: {SIZES["font_normal"]}pt;
            }}
            QPushButton:hover {{ background-color: {THEME.red}; }}
            QPushButton:pressed {{ background-color: {THEME.flamingo}; }}
            QPushButton:disabled {{ background-color: {THEME.surface1}; color: {THEME.overlay0}; }}
        """)
        self._btn_exit_seq.clicked.connect(self._on_exit_sequence)
        layout.addWidget(self._btn_exit_seq)

        layout.addStretch()

        # File name display
        self._file_label = QLabel("No file")
        self._file_label.setStyleSheet(
            f"color: {THEME.subtext0}; font-style: italic; font-size: {SIZES['font_small']}pt;"
        )
        layout.addWidget(self._file_label)

        return bar

    def _build_table(self) -> QTableWidget:
        self._table = QTableWidget(0, NUM_COLS)
        self._update_fc_motor_table_headers()
        self._table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self._table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self._table.setAlternatingRowColors(True)
        vertical_header = self._table.verticalHeader()
        horizontal_header = self._table.horizontalHeader()
        if vertical_header is not None:
            vertical_header.setVisible(True)
        if horizontal_header is not None:
            horizontal_header.setSectionResizeMode(
                COL_LABEL, QHeaderView.ResizeMode.Stretch
            )
            for col in range(COL_RC, NUM_COLS):
                horizontal_header.setSectionResizeMode(
                    col, QHeaderView.ResizeMode.ResizeToContents
                )
        self._table.setStyleSheet(f"""
            QTableWidget {{
                background-color: {THEME.base};
                color: {THEME.text};
                gridline-color: {THEME.surface1};
                border: 1px solid {THEME.surface1};
                font-size: {SIZES["font_normal"]}pt;
            }}
            QTableWidget::item {{
                color: {THEME.text};
            }}
            QTableWidget::item:alternate {{
                background-color: {THEME.mantle};
                color: {THEME.text};
            }}
            QTableWidget::item:selected,
            QTableWidget::item:selected:alternate {{
                background-color: {THEME.blue};
                color: {THEME.base};
            }}
            QHeaderView::section {{
                background-color: {THEME.surface0};
                color: {THEME.subtext1};
                border: 1px solid {THEME.surface1};
                padding: 4px;
                font-weight: bold;
            }}
        """)

        # Color motor column headers to match joint accent colors
        for motor_idx, col in enumerate(range(COL_RC, NUM_COLS)):
            item = self._table.horizontalHeaderItem(col)
            if item:
                item.setForeground(QBrush(QColor(JOINT_COLORS[motor_idx])))

        self._table.itemChanged.connect(self._on_table_item_changed)
        self._table.itemSelectionChanged.connect(self._on_table_selection_changed)

        self._table.setContextMenuPolicy(Qt.ContextMenuPolicy.CustomContextMenu)
        self._table.customContextMenuRequested.connect(self._on_table_context_menu)
        return self._table

    def _build_row_buttons(self) -> QWidget:
        w = QWidget()
        layout = QHBoxLayout(w)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(SIZES["spacing_small"])

        small_style = f"""
            QPushButton {{
                background-color: {THEME.surface1};
                color: {THEME.text};
                border: 1px solid {THEME.surface2};
                border-radius: 3px;
                padding: 3px 8px;
                font-size: {SIZES["font_small"]}pt;
            }}
            QPushButton:hover {{ background-color: {THEME.surface2}; }}
            QPushButton:pressed {{ background-color: {THEME.surface0}; }}
            QPushButton:disabled {{ color: {THEME.overlay0}; }}
        """

        self._btn_add = QPushButton("+ Add Keyframe")
        self._btn_add.setStyleSheet(small_style)
        self._btn_add.clicked.connect(self._on_add_keyframe)
        layout.addWidget(self._btn_add)

        self._btn_insert = QPushButton("↥ Insert Above")
        self._btn_insert.setStyleSheet(small_style)
        self._btn_insert.clicked.connect(self._on_insert_keyframe_above)
        layout.addWidget(self._btn_insert)

        self._btn_remove = QPushButton("− Remove Selected")
        self._btn_remove.setStyleSheet(small_style)
        self._btn_remove.clicked.connect(self._on_remove_keyframe)
        layout.addWidget(self._btn_remove)

        self._btn_capture = QPushButton("⊙ Capture Current Positions")
        self._btn_capture.setToolTip(
            "Fill selected row with live motor positions from telemetry"
        )
        self._btn_capture.setStyleSheet(f"""
            QPushButton {{
                background-color: {THEME.teal};
                color: {THEME.crust};
                border-radius: 3px;
                padding: 3px 10px;
                font-size: {SIZES["font_small"]}pt;
            }}
            QPushButton:hover {{ background-color: {THEME.green}; }}
            QPushButton:pressed {{ background-color: {THEME.teal}; }}
            QPushButton:disabled {{ background-color: {THEME.surface1}; color: {THEME.overlay0}; }}
        """)
        self._btn_capture.clicked.connect(self._on_capture_positions)
        layout.addWidget(self._btn_capture)

        layout.addStretch()
        return w

    def _build_step_bar(self) -> QFrame:
        bar = QFrame()
        bar.setStyleSheet(f"background-color: {THEME.surface0}; border-radius: 4px;")
        layout = QHBoxLayout(bar)
        layout.setContentsMargins(
            SIZES["margin_small"],
            SIZES["margin_small"],
            SIZES["margin_small"],
            SIZES["margin_small"],
        )
        layout.setSpacing(SIZES["spacing_medium"])

        layout.addWidget(QLabel("Step:"))

        self._btn_step_bwd = QPushButton("◀  Step Back")
        self._btn_step_bwd.setToolTip("Step backward to the previous keyframe  (<)")
        self._btn_step_bwd.setStyleSheet(f"""
            QPushButton {{
                background-color: {THEME.peach};
                color: {THEME.crust};
                border-radius: 4px;
                padding: 5px 14px;
                font-weight: bold;
                font-size: {SIZES["font_normal"]}pt;
            }}
            QPushButton:hover {{ background-color: {THEME.yellow}; }}
            QPushButton:pressed {{ background-color: {THEME.peach}; }}
            QPushButton:disabled {{ background-color: {THEME.surface1}; color: {THEME.overlay0}; }}
        """)
        self._btn_step_bwd.clicked.connect(self._on_step_backward)
        layout.addWidget(self._btn_step_bwd)

        self._btn_step_fwd = QPushButton("Step Fwd  ▶")
        self._btn_step_fwd.setToolTip("Step forward to the next keyframe  (>)")
        self._btn_step_fwd.setStyleSheet(f"""
            QPushButton {{
                background-color: {THEME.green};
                color: {THEME.crust};
                border-radius: 4px;
                padding: 5px 14px;
                font-weight: bold;
                font-size: {SIZES["font_normal"]}pt;
            }}
            QPushButton:hover {{ background-color: {THEME.teal}; }}
            QPushButton:disabled {{ background-color: {THEME.surface1}; color: {THEME.overlay0}; }}
        """)
        self._btn_step_fwd.clicked.connect(self._on_step_forward)
        layout.addWidget(self._btn_step_fwd)

        self._btn_step_goto = QPushButton("Go To")
        self._btn_step_goto.setToolTip(
            "Jump directly to selected keyframe index  (@idx)"
        )
        self._btn_step_goto.setStyleSheet(f"""
            QPushButton {{
                background-color: {THEME.blue};
                color: {THEME.crust};
                border-radius: 4px;
                padding: 5px 12px;
                font-weight: bold;
                font-size: {SIZES["font_normal"]}pt;
            }}
            QPushButton:hover {{ background-color: {THEME.sapphire}; }}
            QPushButton:pressed {{ background-color: {THEME.lavender}; }}
            QPushButton:disabled {{ background-color: {THEME.surface1}; color: {THEME.overlay0}; }}
        """)
        self._btn_step_goto.clicked.connect(self._on_step_goto)
        layout.addWidget(self._btn_step_goto)

        self._spin_step_goto = QSpinBox()
        self._spin_step_goto.setRange(0, 0)
        self._spin_step_goto.setFixedWidth(scaled(80))
        self._spin_step_goto.setToolTip("0-based keyframe index")
        self._spin_step_goto.valueChanged.connect(
            lambda _v: self._update_button_states()
        )
        layout.addWidget(self._spin_step_goto)

        self._chk_auto_run = QCheckBox("Auto Run")
        self._chk_auto_run.setToolTip("Automatically advance through sequence")
        self._chk_auto_run.toggled.connect(self._serial_handler.seq_auto_run)
        layout.addWidget(self._chk_auto_run)

        layout.addStretch()
        return bar

    def _build_curb_height_bar(self) -> QFrame:
        bar = QFrame()
        bar.setStyleSheet(f"background-color: {THEME.surface0}; border-radius: 4px;")
        layout = QHBoxLayout(bar)
        layout.setContentsMargins(
            SIZES["margin_small"],
            SIZES["margin_small"],
            SIZES["margin_small"],
            SIZES["margin_small"],
        )
        layout.setSpacing(SIZES["spacing_medium"])

        layout.addWidget(QLabel("Curb Height:"))

        self._edit_curb_height = QLineEdit()
        self._edit_curb_height.setValidator(QDoubleValidator(-12.0, 12.0, 2))
        self._edit_curb_height.setPlaceholderText("inches")
        self._edit_curb_height.setFixedWidth(scaled(80))
        self._edit_curb_height.setToolTip(
            "Front-caster height above the road [inch]. Press Enter to move."
        )
        self._edit_curb_height.returnPressed.connect(self._on_go_to_curb_height)
        layout.addWidget(self._edit_curb_height)

        layout.addWidget(QLabel("in"))

        self._btn_curb_height = QPushButton("Go to Curb Height")
        self._btn_curb_height.setToolTip(
            "Run wheel_ticks_for_curb() with the base level and FC held at its "
            "current position, then move RC, ML and MR to the result"
        )
        self._btn_curb_height.setStyleSheet(f"""
            QPushButton {{
                background-color: {THEME.mauve};
                color: {THEME.crust};
                border-radius: 4px;
                padding: 5px 12px;
                font-weight: bold;
                font-size: {SIZES["font_normal"]}pt;
            }}
            QPushButton:hover {{ background-color: {THEME.lavender}; }}
            QPushButton:pressed {{ background-color: {THEME.mauve}; }}
            QPushButton:disabled {{ background-color: {THEME.surface1}; color: {THEME.overlay0}; }}
        """)
        self._btn_curb_height.clicked.connect(self._on_go_to_curb_height)
        layout.addWidget(self._btn_curb_height)

        layout.addSpacing(SIZES["spacing_medium"])

        self._btn_curb_traverse = QPushButton()
        self._btn_curb_traverse.setToolTip(
            "Same steps as the curb ascend in the control node: move to the "
            "calibration position, measure the curb height with LUCI, move FC "
            f"to {CURB_FC_TICK:g}, then move to the curb-height pose. Click "
            "again to cancel."
        )
        self._btn_curb_traverse.setStyleSheet(f"""
            QPushButton {{
                background-color: {THEME.teal};
                color: {THEME.crust};
                border-radius: 4px;
                padding: 5px 12px;
                font-weight: bold;
                font-size: {SIZES["font_normal"]}pt;
            }}
            QPushButton:hover {{ background-color: {THEME.green}; }}
            QPushButton:pressed {{ background-color: {THEME.teal}; }}
            QPushButton:disabled {{ background-color: {THEME.surface1}; color: {THEME.overlay0}; }}
        """)
        self._btn_curb_traverse.clicked.connect(self._on_curb_traverse)
        layout.addWidget(self._btn_curb_traverse)

        layout.addStretch()
        return bar

    def _build_status_bar(self) -> QLabel:
        self._status_label = QLabel("No sequence active")
        self._status_label.setStyleSheet(
            f"color: {THEME.subtext1}; font-size: {SIZES['font_small']}pt;"
            f" padding: 2px 4px; background-color: {THEME.mantle}; border-radius: 3px;"
        )
        self._status_label.setAlignment(
            Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter
        )
        self._status_label.setFixedHeight(scaled(22))
        return self._status_label

    # ------------------------------------------------------------------ #
    #  Signal wiring                                                        #
    # ------------------------------------------------------------------ #

    def _wire_signals(self):
        self._serial_handler.seq_ack_received.connect(self._on_seq_ack)
        self._serial_handler.seq_status_received.connect(self._on_seq_status)
        self._data_store.state_changed.connect(self._on_robot_state_changed)
        self._data_store.fc_motor_backend_changed.connect(
            self._update_fc_motor_table_headers
        )

    def _motor_names(self) -> List[str]:
        fc_r, fc_l = get_fc_motor_sequence_names(self._data_store.fc_motor_backend)
        return MOTOR_NAMES_BASE + [fc_r, fc_l]

    def _update_fc_motor_table_headers(self, _backend: str = ""):
        headers = ["Label"] + self._motor_names()
        self._table.setHorizontalHeaderLabels(headers)

    # ------------------------------------------------------------------ #
    #  Table population                                                     #
    # ------------------------------------------------------------------ #

    def _populate_table(self):
        self._table.blockSignals(True)
        self._table.clearContents()
        self._table.setRowCount(ROWS_PER_KEYFRAME * len(self._keyframes))
        for keyframe_idx, kf in enumerate(self._keyframes):
            self._set_keyframe_rows(keyframe_idx, kf)
        vertical_labels: List[str] = []
        for i in range(len(self._keyframes)):
            vertical_labels.extend([f"Step {i}", "dur", "guard", "LUCI"])
        self._table.setVerticalHeaderLabels(vertical_labels)
        self._table.blockSignals(False)
        self._sync_step_goto_range()
        self._highlight_active_step()

    def _keyframe_row_base(self, keyframe_index: int) -> int:
        return ROWS_PER_KEYFRAME * keyframe_index

    def _set_keyframe_rows(self, keyframe_index: int, kf: Keyframe):
        position_row = self._keyframe_row_base(keyframe_index)
        duration_row = position_row + ROW_DURATION
        guard_row = position_row + ROW_GUARD
        carriage_row = position_row + ROW_CARRIAGE
        self._table.blockSignals(True)

        label_item = QTableWidgetItem(kf.label or f"Step {keyframe_index}")
        self._table.setItem(position_row, COL_LABEL, label_item)

        for motor_idx in range(NUM_MOTORS):
            col = COL_RC + motor_idx
            val = kf.targets[motor_idx]
            if val is None:
                item = QTableWidgetItem(INACTIVE_TEXT)
                item.setForeground(QBrush(QColor(THEME.overlay0)))
                item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
            else:
                text = f"{val:.1f}"
                if kf.relative[motor_idx]:
                    text = f"Δ{text}"
                item = QTableWidgetItem(text)
                item.setForeground(QBrush(QColor(JOINT_COLORS[motor_idx])))
                item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
            if kf.relative[motor_idx]:
                item.setBackground(QBrush(QColor(THEME.surface1)))
            self._table.setItem(position_row, col, item)

        dur_label_item = QTableWidgetItem("dur")
        dur_label_item.setFlags(dur_label_item.flags() & ~Qt.ItemFlag.ItemIsEditable)
        dur_label_item.setForeground(QBrush(QColor(THEME.overlay0)))
        dur_label_item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
        dur_label_item.setBackground(QBrush(QColor(THEME.crust)))
        self._table.setItem(duration_row, COL_LABEL, dur_label_item)

        for motor_idx in range(NUM_MOTORS):
            col = COL_RC + motor_idx
            override = kf.motor_durations[motor_idx]
            value = override if override is not None else kf.duration_ms
            dur_item = QTableWidgetItem(str(value))
            dur_item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
            if override is None:
                dur_item.setForeground(QBrush(QColor(THEME.subtext0)))
            dur_item.setBackground(QBrush(QColor(THEME.crust)))
            self._table.setItem(duration_row, col, dur_item)

        # Guard row
        guard_label_item = QTableWidgetItem("guard")
        guard_label_item.setFlags(
            guard_label_item.flags() & ~Qt.ItemFlag.ItemIsEditable
        )
        guard_label_item.setForeground(QBrush(QColor(THEME.overlay0)))
        guard_label_item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
        guard_label_item.setBackground(QBrush(QColor(THEME.surface0)))
        self._table.setItem(guard_row, COL_LABEL, guard_label_item)

        for motor_idx in range(NUM_MOTORS):
            col = COL_RC + motor_idx
            condition = kf.guard_condition[motor_idx]
            threshold = kf.guard_threshold[motor_idx]
            if condition == 1:  # GUARD_GREATER_THAN
                text = f">{threshold:.0f}"
                color = THEME.green
            elif condition == 2:  # GUARD_LESS_THAN
                text = f"<{threshold:.0f}"
                color = THEME.peach
            else:
                text = INACTIVE_TEXT
                color = THEME.overlay0
            guard_item = QTableWidgetItem(text)
            guard_item.setForeground(QBrush(QColor(color)))
            guard_item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
            guard_item.setBackground(QBrush(QColor(THEME.surface0)))
            self._table.setItem(guard_row, col, guard_item)

        # LUCI carriage return row (single int: -1, 0, 1)
        carriage_label_item = QTableWidgetItem("LUCI")
        carriage_label_item.setFlags(
            carriage_label_item.flags() & ~Qt.ItemFlag.ItemIsEditable
        )
        carriage_label_item.setToolTip(CARRIAGE_RETURN_TOOLTIP)
        carriage_label_item.setForeground(QBrush(QColor(THEME.overlay0)))
        carriage_label_item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
        carriage_label_item.setBackground(QBrush(QColor(THEME.mantle)))
        self._table.setItem(carriage_row, COL_LABEL, carriage_label_item)

        cr = int(kf.carriage_return)
        if cr > 0:
            cr_text, cr_color = str(cr), THEME.green
        elif cr < 0:
            cr_text, cr_color = str(cr), THEME.peach
        else:
            cr_text, cr_color = "0", THEME.subtext0
        cr_item = QTableWidgetItem(cr_text)
        cr_item.setToolTip(CARRIAGE_RETURN_TOOLTIP)
        cr_item.setForeground(QBrush(QColor(cr_color)))
        cr_item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
        cr_item.setBackground(QBrush(QColor(THEME.mantle)))
        self._table.setItem(carriage_row, COL_RC, cr_item)

        for col in range(COL_FC, NUM_COLS):
            hint = QTableWidgetItem("—")
            hint.setFlags(hint.flags() & ~Qt.ItemFlag.ItemIsEditable)
            hint.setForeground(QBrush(QColor(THEME.overlay0)))
            hint.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
            hint.setBackground(QBrush(QColor(THEME.mantle)))
            self._table.setItem(carriage_row, col, hint)

        self._table.blockSignals(False)

    def _highlight_active_step(self):
        self._table.blockSignals(True)
        normal_font = QFont()
        bold_font = QFont()
        bold_font.setBold(True)

        direction = 0
        if self._prev_robot_step > self._robot_step:
            direction = -1
        elif self._prev_robot_step < self._robot_step:
            direction = 1

        back_tint = QColor(THEME.blue).lighter(180)
        fwd_tint = QColor(THEME.green).lighter(180)

        active_rows = set()
        if 0 <= self._robot_step < len(self._keyframes):
            base = self._keyframe_row_base(self._robot_step)
            active_rows = {
                base + ROW_POSITION,
                base + ROW_DURATION,
                base + ROW_GUARD,
                base + ROW_CARRIAGE,
            }

        for row in range(self._table.rowCount()):
            font = bold_font if row in active_rows else normal_font
            for col in range(NUM_COLS):
                try:
                    item = self._table.item(row, col)
                except RuntimeError:
                    continue
                if item is None:
                    continue
                try:
                    item.setFont(font)
                    self._apply_base_cell_background(row, col, item)
                    if row in active_rows:
                        if direction < 0:
                            item.setBackground(QBrush(back_tint))
                        elif direction > 0:
                            item.setBackground(QBrush(fwd_tint))
                except RuntimeError:
                    continue
        self._table.blockSignals(False)

    def _apply_base_cell_background(self, row: int, col: int, item: QTableWidgetItem):
        sub = row % ROWS_PER_KEYFRAME
        if sub == ROW_DURATION:
            item.setBackground(QBrush(QColor(THEME.crust)))
            return
        if sub == ROW_GUARD:
            item.setBackground(QBrush(QColor(THEME.surface0)))
            return
        if sub == ROW_CARRIAGE:
            item.setBackground(QBrush(QColor(THEME.mantle)))
            return

        # position row — check for relative highlight
        if COL_RC <= col <= COL_OD_L:
            kf_idx = row // ROWS_PER_KEYFRAME
            motor_idx = col - COL_RC
            if (
                0 <= kf_idx < len(self._keyframes)
                and self._keyframes[kf_idx].relative[motor_idx]
            ):
                item.setBackground(QBrush(QColor(THEME.surface1)))
                return
        item.setBackground(QBrush())

    def _sync_step_goto_range(self):
        max_idx = max(0, len(self._keyframes) - 1)
        self._spin_step_goto.blockSignals(True)
        self._spin_step_goto.setRange(0, max_idx)
        if self._robot_step >= 0 and self._robot_step <= max_idx:
            self._spin_step_goto.setValue(self._robot_step)
        elif self._spin_step_goto.value() > max_idx:
            self._spin_step_goto.setValue(max_idx)
        self._spin_step_goto.blockSignals(False)

    # ------------------------------------------------------------------ #
    #  Table → data model sync                                             #
    # ------------------------------------------------------------------ #

    @pyqtSlot(QTableWidgetItem)
    def _on_table_item_changed(self, item: QTableWidgetItem):
        row = item.row()
        col = item.column()
        kf_idx = row // ROWS_PER_KEYFRAME
        if row < 0 or kf_idx < 0 or kf_idx >= len(self._keyframes):
            return
        kf = self._keyframes[kf_idx]
        text = item.text().strip()
        sub_row = row % ROWS_PER_KEYFRAME
        is_position_row = sub_row == ROW_POSITION

        if is_position_row and col == COL_LABEL:
            kf.label = text

        elif is_position_row and COL_RC <= col <= COL_OD_L:
            motor_idx = col - COL_RC
            parse_text = text[1:] if text.startswith("Δ") else text
            if parse_text == INACTIVE_TEXT or parse_text == "" or parse_text == "-":
                kf.targets[motor_idx] = None
            else:
                try:
                    kf.targets[motor_idx] = float(parse_text)
                except ValueError:
                    pass

        elif sub_row == ROW_DURATION and COL_RC <= col <= COL_OD_L:
            motor_idx = col - COL_RC
            if text in {"", "-", INACTIVE_TEXT}:
                kf.motor_durations[motor_idx] = None
            else:
                try:
                    kf.motor_durations[motor_idx] = max(0, int(float(text)))
                except ValueError:
                    pass

        elif sub_row == ROW_CARRIAGE and col == COL_RC:
            try:
                kf.carriage_return = int(float(text))
            except ValueError:
                pass

        elif sub_row == ROW_GUARD and COL_RC <= col <= COL_OD_L:
            # Guard row edit
            motor_idx = col - COL_RC
            if text.startswith(">"):
                try:
                    kf.guard_condition[motor_idx] = 1  # GUARD_GREATER_THAN
                    kf.guard_threshold[motor_idx] = float(text[1:])
                except ValueError:
                    pass
            elif text.startswith("<"):
                try:
                    kf.guard_condition[motor_idx] = 2  # GUARD_LESS_THAN
                    kf.guard_threshold[motor_idx] = float(text[1:])
                except ValueError:
                    pass
            else:
                kf.guard_condition[motor_idx] = 0  # GUARD_NONE
                kf.guard_threshold[motor_idx] = 0.0

        self._set_keyframe_rows(kf_idx, kf)
        self._uploaded = False
        self._update_button_states()

    def _on_table_context_menu(self, pos):
        item = self._table.itemAt(pos)
        if item is None:
            return

        row = item.row()
        col = item.column()
        if row % ROWS_PER_KEYFRAME != ROW_POSITION or not (COL_RC <= col <= COL_OD_L):
            return

        kf_idx = row // ROWS_PER_KEYFRAME
        if kf_idx < 0 or kf_idx >= len(self._keyframes):
            return

        motor_idx = col - COL_RC
        kf = self._keyframes[kf_idx]
        kf.relative[motor_idx] = not kf.relative[motor_idx]
        self._set_keyframe_rows(kf_idx, kf)
        self._uploaded = False
        self._update_button_states()

    # ------------------------------------------------------------------ #
    #  Toolbar actions                                                      #
    # ------------------------------------------------------------------ #

    def _on_new(self):
        if self._keyframes:
            reply = QMessageBox.question(
                self,
                "New Sequence",
                "Discard current sequence and start fresh?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            )
            if reply != QMessageBox.StandardButton.Yes:
                return
        self._keyframes = []
        self._uploaded = False
        self._current_file = None
        self._file_label.setText("New sequence (unsaved)")
        self._populate_table()
        self._update_button_states()

    def _on_load(self):
        path, _ = QFileDialog.getOpenFileName(
            self,
            "Load Sequence",
            "",
            "JSON Files (*.json);;All Files (*)",
            options=QFileDialog.Option.DontUseNativeDialog,
        )
        if not path:
            return
        try:
            with open(path, "r") as f:
                data = json.load(f)
            keyframes_data = data.get(
                "keyframes", data if isinstance(data, list) else []
            )
            self._keyframes = [Keyframe.from_dict(d) for d in keyframes_data]
            self._uploaded = False
            self._current_file = path
            self._file_label.setText(os.path.basename(path))
            self._populate_table()
            self._update_button_states()
        except Exception as e:
            QMessageBox.critical(self, "Load Error", f"Failed to load sequence:\n{e}")

    def _on_save(self):
        if self._current_file:
            self._save_to_file(self._current_file)
        else:
            self._on_save_as()

    def _on_save_as(self):
        path, _ = QFileDialog.getSaveFileName(
            self,
            "Save Sequence",
            "",
            "JSON Files (*.json);;All Files (*)",
            options=QFileDialog.Option.DontUseNativeDialog,
        )
        if not path:
            return
        if not path.endswith(".json"):
            path += ".json"
        self._save_to_file(path)

    def _save_to_file(self, path: str):
        try:
            data = {
                "name": os.path.splitext(os.path.basename(path))[0],
                "keyframes": [kf.to_dict() for kf in self._keyframes],
            }
            with open(path, "w") as f:
                json.dump(data, f, indent=2)
            self._current_file = path
            self._file_label.setText(os.path.basename(path))
            self._set_status(f"Saved to {os.path.basename(path)}")
        except Exception as e:
            QMessageBox.critical(self, "Save Error", f"Failed to save sequence:\n{e}")

    def _on_send_to_robot(self):
        if not self._keyframes:
            QMessageBox.warning(
                self, "No Sequence", "Add at least one keyframe before sending."
            )
            return

        # Enter sequence mode on the robot
        self._serial_handler.enter_sequence_mode(True)
        self._uploaded = False
        self._start_after_upload = False
        self._auto_run_after_upload = False

        # Build the upload queue and send all keyframes
        self._upload_pending = list(range(len(self._keyframes)))
        self._set_status(f"Uploading {len(self._keyframes)} keyframe(s)…")

        for idx, kf in enumerate(self._keyframes):
            targets = [t if t is not None else 0.0 for t in kf.targets]
            active = [t is not None for t in kf.targets]
            durations = [
                kf.motor_durations[i]
                if kf.motor_durations[i] is not None
                else kf.duration_ms
                for i in range(NUM_MOTORS)
            ]
            self._serial_handler.send_keyframe(
                idx,
                targets,
                active,
                durations,
                kf.relative,
                carriage_return=kf.carriage_return,
                guard_threshold=kf.guard_threshold,
                guard_condition=kf.guard_condition,
            )

        # Start a timeout — if not all ACKs arrive within 3s, warn the user
        self._upload_timer.start(3000)
        self._update_button_states()

    def _on_go_to_curb_height(self):
        """Upload and run one keyframe from wheel_ticks_for_curb()."""
        title = "Curb Height"
        if self._busy(title):
            return
        try:
            height_in = float(self._edit_curb_height.text().strip())
        except ValueError:
            QMessageBox.warning(self, title, "Enter a curb height in inches.")
            return
        if not self._serial_handler.is_connected:
            QMessageBox.warning(self, title, "Connect to the robot first.")
            return

        kf = self._solve_curb_pose(height_in, title)
        if kf is None or not self._confirm_replace_sequence(title):
            return
        self._run_single_keyframe(kf)
        rc, fc, ml, mr = kf.targets[:4]
        self._set_status(
            f"Uploading {kf.label}: RC {rc:.1f}, FC {fc:.1f}, "
            f"ML {ml:.1f}, MR {mr:.1f}…"
        )

    def is_busy(self) -> bool:
        """Uploading, stepping, or running a curb traverse or sequence."""
        return bool(
            self._upload_pending
            or self._robot_state != 0
            or self._traverse_phase
            or self._run_label
        )

    def _busy(self, title: str) -> bool:
        if self.is_busy():
            QMessageBox.information(
                self, title, "Wait for the current upload or step to finish."
            )
            return True
        return False

    def _solve_curb_pose(self, height_in: float, title: str) -> Optional[Keyframe]:
        """Keyframe for height_in with FC held where it is, or None if not sent."""
        fc_joint = self._data_store.get_joint(FC_JOINT_ID)
        if fc_joint is None or not fc_joint.positions:
            # Without telemetry FC would read 0 and be commanded to the top
            QMessageBox.warning(
                self, title, "No FC position from telemetry yet; not sent."
            )
            return None
        fc_tick = fc_joint.current_position

        try:
            model = load_driver_module("curb_height_model")
        except Exception as e:
            QMessageBox.critical(
                self,
                title,
                f"Could not load curb_height_model.py:\n{e}\n\n"
                f"Expected in {DRIVER_PACKAGE_DIR}",
            )
            return None

        try:
            sol = model.wheel_ticks_for_curb(
                height_in, CURB_HEIGHT_BODY_ANGLE_DEG, fc_tick=fc_tick
            )
        except ValueError as e:
            QMessageBox.warning(self, title, f"Pose unreachable; not sent.\n\n{e}")
            return None
        if not sol.within_limits:
            QMessageBox.warning(
                self,
                title,
                "Pose is outside the soft limits; not sent.\n\n"
                + "\n".join(sol.warnings),
            )
            return None
        if sol.warnings:
            reply = QMessageBox.question(
                self,
                title,
                "\n".join(sol.warnings) + "\n\nSend anyway?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            )
            if reply != QMessageBox.StandardButton.Yes:
                return None

        return _absolute_keyframe(
            f"{CURB_HEIGHT_LABEL_PREFIX} {height_in:.2f} in",
            sol.keyframe_targets(include_carriage=False),
        )

    def confirm_replace_sequence(self, title: str) -> bool:
        return self._confirm_replace_sequence(title)

    def _confirm_replace_sequence(self, title: str) -> bool:
        """Ask before replacing a sequence the curb-height tools did not make."""
        if all(_is_generated(kf) for kf in self._keyframes):
            return True
        reply = QMessageBox.question(
            self,
            title,
            "Replace the current sequence with the curb-height pose?",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
        )
        return reply == QMessageBox.StandardButton.Yes

    def _run_single_keyframe(self, kf: Keyframe):
        """Show kf as the whole sequence, upload it and step into it once ACKed."""
        self._keyframes = [kf]
        self._current_file = None
        self._file_label.setText(f"{kf.label} (unsaved)")
        self._populate_table()
        self._on_send_to_robot()
        self._start_after_upload = True

    # ------------------------------------------------------------------ #
    #  Curb traverse setup                                                 #
    # ------------------------------------------------------------------ #

    def start_curb_traverse(
        self, settings: Optional[CurbFilterSettings] = None
    ) -> bool:
        """Start the curb traverse setup; False if it did not start.

        With settings, the chair settles before measuring and the readings
        are filtered as they say; without, the driver's get_curb_height().
        """
        if self._traverse_phase is None:
            self._pending_traverse_settings = settings
            self._on_curb_traverse()
            self._pending_traverse_settings = None
        return self._traverse_phase is not None

    def _on_curb_traverse(self):
        """Calibration position, measure curb, FC to 90, then the curb pose."""
        title = "Curb Traverse"
        if self._traverse_phase is not None:
            self._on_exit_sequence()  # the button cancels while running
            return
        if self._busy(title):
            return
        if not self._serial_handler.is_connected:
            QMessageBox.warning(self, title, "Connect to the robot first.")
            return
        monitor = self._curb_monitor
        if monitor is None or monitor.line_fits_stream is None:
            error = monitor.load_error if monitor is not None else "no LUCI monitor"
            QMessageBox.critical(
                self, title, f"Could not load line_fits_stream.py:\n{error}"
            )
            return
        if not self._confirm_replace_sequence(title):
            return

        self._traverse_height_in = None
        self._traverse_settings = self._pending_traverse_settings
        self._traverse_measurement = None
        self._settle_note = ""
        self._traverse_phase = "calibration"
        self._run_traverse_step(
            _absolute_keyframe(CALIBRATION_POSE_LABEL, CALIBRATION_POSE_TARGETS)
        )

    def _run_traverse_step(self, kf: Keyframe):
        self._traverse_step_started = False
        self._run_single_keyframe(kf)
        self._traverse_timer.start(CURB_TRAVERSE_STEP_TIMEOUT_MS)
        self._update_button_states()

    def _on_traverse_step_done(self):
        self._traverse_timer.stop()
        if self._traverse_phase == "calibration":
            if self._traverse_settings is None:
                self._traverse_phase = "measuring"
                self._start_measuring()
            else:
                self._start_settling()
        elif self._traverse_phase == "fc":
            # Not "fc" while a dialog may be open, so a later status cannot
            # finish this step twice
            self._traverse_phase = "solving"
            kf = self._solve_curb_pose(self._traverse_height_in, "Curb Traverse")
            if self._traverse_phase != "solving":
                return  # canceled while the dialog was open
            if kf is None:
                self._abort_traverse("curb pose not sent")
                return
            self._traverse_phase = "pose"
            self._run_traverse_step(kf)
        elif self._traverse_phase == "pose":
            self._traverse_phase = None
            summary = (
                self._traverse_measurement.summary()
                if self._traverse_measurement is not None
                else f"{self._traverse_height_in:.2f} in"
            )
            self._set_status(
                f"Curb traverse setup done: {summary}{self._settle_note}",
                color=THEME.green,
            )
            self.curb_traverse_finished.emit(True, summary + self._settle_note)
        self._update_button_states()

    def _start_settling(self):
        self._traverse_phase = "settling"
        self._settle_history.clear()
        self._settle_start = time.monotonic()
        self._settle_note = ""
        self._set_status("Waiting for the chair to settle…", color=THEME.yellow)
        self._settle_timer.start(SETTLE_POLL_MS)

    def _check_settled(self):
        if self._traverse_phase != "settling":
            self._settle_timer.stop()
            return
        now = time.monotonic()
        positions = []
        for i in range(len(CALIBRATION_POSE_TARGETS)):
            joint = self._data_store.get_joint(i + 1)
            positions.append(joint.current_position if joint else float("nan"))
        self._settle_history.append((now, positions))
        while self._settle_history[0][0] < now - SETTLE_STEADY_WINDOW_S:
            self._settle_history.popleft()

        at_target = all(
            abs(pos - target) <= tol
            for pos, target, tol in zip(
                positions, CALIBRATION_POSE_TARGETS, SETTLE_TARGET_TOL_TICKS
            )
        )
        window_full = now - self._settle_start >= SETTLE_STEADY_WINDOW_S
        steady = window_full and all(
            max(p[i] for _, p in self._settle_history)
            - min(p[i] for _, p in self._settle_history)
            <= SETTLE_STEADY_TICKS[i]
            for i in range(len(positions))
        )
        timed_out = now - self._settle_start >= SETTLE_TIMEOUT_S
        if not (at_target and steady) and not timed_out:
            return
        self._settle_timer.stop()
        if not (at_target and steady):
            self._settle_note = (
                f" (chair not fully settled after {SETTLE_TIMEOUT_S:g} s)"
            )
        self._set_status(
            f"Settled{self._settle_note} — measuring in {SETTLE_DELAY_MS / 1000:g} s…",
            color=THEME.yellow,
        )
        self._settle_delay_timer.start(SETTLE_DELAY_MS)

    def _start_measuring(self):
        if self._traverse_phase not in ("settling", "measuring"):
            return  # canceled during the settle delay
        self._traverse_phase = "measuring"
        self._set_status("Measuring curb height with LUCI…", color=THEME.yellow)
        threading.Thread(
            target=self._measure_curb_height,
            args=(self._curb_monitor.ip, self._traverse_settings),
            daemon=True,
        ).start()

    def _stop_traverse_timers(self):
        self._traverse_timer.stop()
        self._settle_timer.stop()
        self._settle_delay_timer.stop()

    def _measure_curb_height(self, ip: str, settings: Optional[CurbFilterSettings]):
        # Runs on a worker thread; the result is handled on the GUI thread
        lfs = self._curb_monitor.line_fits_stream
        try:
            if settings is None:
                result = lfs.get_curb_height(ip)
            else:
                samples = lfs.collect_max_heights(
                    ip, settings.num_samples, timeout_s=settings.timeout_s
                )
                result = measure(samples, settings)
                if not result.spread_ok:
                    result = lfs.CurbHeightError(
                        f"readings vary by {result.spread_in:.2f} in, more than "
                        f"the {settings.max_spread_in:g} in limit"
                    )
        except Exception as e:
            result = e
        self._curb_height_measured.emit(result)

    @pyqtSlot(object)
    def _on_traverse_height_measured(self, result):
        if self._traverse_phase != "measuring":
            return  # canceled while measuring
        if isinstance(result, Exception):
            self._abort_traverse(f"Curb height could not be determined: {result}")
            return
        if isinstance(result, CurbMeasurement):
            self._traverse_measurement = result
            result = result.height_in
        self._traverse_height_in = result
        self._set_status(f"Curb height {result:.2f} in — moving {CURB_FC_LABEL}…")
        self._traverse_phase = "fc"
        self._run_traverse_step(_absolute_keyframe(CURB_FC_LABEL, [None, CURB_FC_TICK]))

    def _abort_traverse(self, reason: str):
        """Stop the traverse where it is; the last pose stays held."""
        if self._traverse_phase is None:
            return
        self._traverse_phase = None
        self._stop_traverse_timers()
        self._start_after_upload = False
        self._set_status(f"Curb traverse aborted: {reason}", color=THEME.red)
        self._update_button_states()
        self.curb_traverse_finished.emit(False, reason)
        QMessageBox.warning(self, "Curb Traverse", f"Curb traverse aborted:\n{reason}")

    # ------------------------------------------------------------------ #
    #  Whole-sequence runs (curb climb tab)                                #
    # ------------------------------------------------------------------ #

    def run_keyframes(self, keyframes: List[Keyframe], label: str):
        """Show keyframes as the sequence, upload them and auto-run to the end.

        run_finished is emitted when the last keyframe finishes, or when the
        run is canceled, times out or hits an ESTOP.
        """
        self._keyframes = list(keyframes)
        self._current_file = None
        self._file_label.setText(f"{label} (running)")
        self._populate_table()
        self._on_send_to_robot()
        self._start_after_upload = True
        self._auto_run_after_upload = True
        self._run_label = label
        self._run_started = False
        self._run_timer.start(SEQUENCE_RUN_TIMEOUT_MS)
        self._update_button_states()

    def _finish_run(self, success: bool, message: str):
        if self._run_label is None:
            return
        label = self._run_label
        self._run_label = None
        self._run_timer.stop()
        self._set_status(
            f"{label}: {message}", color=THEME.green if success else THEME.red
        )
        self._update_button_states()
        self.run_finished.emit(success, message)

    @pyqtSlot(int)
    def _on_robot_state_changed(self, state: int):
        # On ESTOP stop tracking, but send nothing: the firmware accepts B1:0
        # during ESTOP and it would clear the ESTOP.
        if state != ROBOT_STATE_ESTOP:
            return
        self._start_after_upload = False
        self._auto_run_after_upload = False
        # The Teensy stops the sequence without a final idle status, so the
        # mirrored step would otherwise look busy until Exit Sequence (B1:0)
        self._upload_timer.stop()
        self._upload_pending = []
        self._uploaded = False
        self._robot_step = -1
        self._prev_robot_step = -1
        self._robot_total = 0
        self._robot_state = 0
        self._highlight_active_step()
        self._update_button_states()
        if self._traverse_phase is not None:
            self._traverse_phase = None
            self._stop_traverse_timers()
            self._set_status("Curb traverse stopped: ESTOP", color=THEME.red)
            self._update_button_states()
            self.curb_traverse_finished.emit(False, "ESTOP")
        self._finish_run(False, "ESTOP")

    def exit_sequence(self):
        """Leave sequence mode (B1:0), as the Exit Sequence button does."""
        self._on_exit_sequence()

    def _on_exit_sequence(self):
        canceled_traverse = self._traverse_phase is not None
        self._traverse_phase = None
        self._stop_traverse_timers()
        self._auto_run_after_upload = False
        if canceled_traverse:
            self.curb_traverse_finished.emit(False, "canceled")
        self._finish_run(False, "canceled")
        self._serial_handler.enter_sequence_mode(False)
        self._uploaded = False
        self._start_after_upload = False
        self._robot_step = -1
        self._prev_robot_step = -1
        self._robot_total = 0
        self._robot_state = 0
        self._highlight_active_step()
        self._set_status(
            "Curb traverse canceled; exited sequence mode"
            if canceled_traverse
            else "Exited sequence mode"
        )
        self._update_button_states()

    # ------------------------------------------------------------------ #
    #  Row management                                                       #
    # ------------------------------------------------------------------ #

    def _on_add_keyframe(self):
        kf = Keyframe()
        kf.label = f"Step {len(self._keyframes)}"
        # Pre-fill with current live positions if available
        self._apply_live_positions(kf)
        self._keyframes.append(kf)
        keyframe_idx = len(self._keyframes) - 1
        self._populate_table()
        self._table.selectRow(self._keyframe_row_base(keyframe_idx))
        self._uploaded = False
        self._sync_step_goto_range()
        self._update_button_states()

    def _on_insert_keyframe_above(self):
        row = self._table.currentRow()
        if row < 0:
            QMessageBox.information(self, "Insert Keyframe", "Select a row first.")
            return
        kf_idx = row // ROWS_PER_KEYFRAME
        if kf_idx >= len(self._keyframes):
            QMessageBox.information(self, "Insert Keyframe", "Select a row first.")
            return
        kf = Keyframe()
        kf.label = "New Step"
        self._apply_live_positions(kf)
        self._keyframes.insert(kf_idx, kf)
        self._populate_table()
        self._table.selectRow(self._keyframe_row_base(kf_idx))
        self._uploaded = False
        self._update_button_states()

    def _on_remove_keyframe(self):
        rows = self._table.selectedItems()
        if not rows:
            return
        row = self._table.currentRow()
        kf_idx = row // ROWS_PER_KEYFRAME
        if 0 <= kf_idx < len(self._keyframes):
            self._keyframes.pop(kf_idx)
            self._populate_table()
            self._uploaded = False
            self._sync_step_goto_range()
            self._update_button_states()

    def _on_capture_positions(self):
        """Fill selected row with live motor positions from telemetry."""
        row = self._table.currentRow()
        if row < 0:
            QMessageBox.information(self, "Capture Positions", "Select a row first.")
            return
        if row % ROWS_PER_KEYFRAME != ROW_POSITION:
            QMessageBox.information(
                self,
                "Capture Positions",
                "Select a position row (Step N), not dur/guard/LUCI.",
            )
            return
        kf_idx = row // ROWS_PER_KEYFRAME
        if kf_idx >= len(self._keyframes):
            QMessageBox.information(self, "Capture Positions", "Select a row first.")
            return
        kf = self._keyframes[kf_idx]
        self._apply_live_positions(kf)
        self._set_keyframe_rows(kf_idx, kf)
        self._set_status(f"Captured live positions into Step {kf_idx}")

    def _apply_live_positions(self, kf: Keyframe):
        for i in range(NUM_MOTORS):
            if i < 8:
                joint_data = self._data_store.get_joint(i + 1)
                if joint_data is None:
                    continue
                if kf.relative[i]:
                    kf.targets[i] = 0.0
                else:
                    kf.targets[i] = round(joint_data.current_position, 1)
            elif i == 8:
                if kf.relative[i]:
                    kf.targets[i] = 0.0
                else:
                    kf.targets[i] = round(self._data_store.fc_caster_r_pos, 2)
            elif i == 9:
                if kf.relative[i]:
                    kf.targets[i] = 0.0
                else:
                    kf.targets[i] = round(self._data_store.fc_caster_l_pos, 2)

    # ------------------------------------------------------------------ #
    #  Step commands                                                        #
    # ------------------------------------------------------------------ #

    def _on_step_forward(self):
        self._serial_handler.seq_step_forward()
        self._set_status("Stepping forward…")

    def _on_step_backward(self):
        self._serial_handler.seq_step_backward()
        self._set_status("Stepping backward…")

    def _on_step_goto(self):
        step_idx = self._spin_step_goto.value()
        if 0 <= step_idx < len(self._keyframes):
            self._serial_handler.seq_goto(step_idx)
            self._set_status(f"Jumping to step {step_idx + 1}…")

    def _on_table_selection_changed(self):
        row = self._table.currentRow()
        keyframe_idx = row // ROWS_PER_KEYFRAME
        if keyframe_idx >= 0 and keyframe_idx <= self._spin_step_goto.maximum():
            self._spin_step_goto.blockSignals(True)
            self._spin_step_goto.setValue(keyframe_idx)
            self._spin_step_goto.blockSignals(False)
        self._update_button_states()

    # ------------------------------------------------------------------ #
    #  Robot response handlers                                             #
    # ------------------------------------------------------------------ #

    @pyqtSlot(int)
    def _on_seq_ack(self, step_idx: int):
        """Called when the robot ACKs a keyframe upload."""
        if step_idx in self._upload_pending:
            self._upload_pending.remove(step_idx)
        if not self._upload_pending:
            self._upload_timer.stop()
            # Mirror the known sequence state locally so step buttons enable
            self._robot_total = len(self._keyframes)
            self._robot_step = -1
            self._prev_robot_step = -1
            self._robot_state = 0
            self._uploaded = True
            if self._start_after_upload:
                self._start_after_upload = False
                if self._auto_run_after_upload:
                    # entering sequence mode clears auto-run on the Teensy
                    self._auto_run_after_upload = False
                    self._serial_handler.seq_auto_run(True)
                    self._chk_auto_run.blockSignals(True)
                    self._chk_auto_run.setChecked(True)
                    self._chk_auto_run.blockSignals(False)
                self._serial_handler.seq_step_forward()
                self._set_status(f"Moving to {self._keyframes[0].label} pose…")
            else:
                self._set_status(
                    f"Upload complete — {len(self._keyframes)} keyframe(s) ready.  "
                    "Press Step Fwd to start."
                )
            self._update_button_states()

    @pyqtSlot(int, int, int)
    def _on_seq_status(self, current_step: int, total_steps: int, state: int):
        self._prev_robot_step = self._robot_step
        self._robot_step = current_step
        self._robot_total = total_steps
        self._robot_state = state
        self._uploaded = total_steps > 0
        self._push_seq_targets()
        self._sync_step_goto_range()
        self._highlight_active_step()

        status_prefix = ""
        if self._prev_robot_step > self._robot_step:
            status_prefix = "↑ "
        elif self._prev_robot_step < self._robot_step:
            status_prefix = "↓ "

        if state == 1:
            self._set_status(
                f"{status_prefix}Step {current_step + 1}/{total_steps} — Interpolating…",
                color=THEME.yellow,
            )
        elif state == 2:
            self._set_status(
                f"{status_prefix}Step {current_step + 1}/{total_steps} — Settling (waiting for motors to reach targets)…",
                color=THEME.peach,
            )
        else:
            self._set_status(
                f"{status_prefix}Step {current_step + 1}/{total_steps} — Ready",
                color=THEME.green,
            )
        self._update_button_states()

        if self._traverse_phase in ("calibration", "fc", "pose"):
            if state != 0:
                self._traverse_step_started = True
            elif self._traverse_step_started:
                self._on_traverse_step_done()

        # With auto-run the Teensy goes straight from one keyframe to the
        # next, so the first idle status after running is the end
        if self._run_label is not None:
            if state != 0:
                self._run_started = True
            elif self._run_started:
                self._finish_run(True, f"done ({total_steps} keyframes)")

    def _push_seq_targets(self):
        targets = {}
        step = self._robot_step
        if 0 <= step < len(self._keyframes):
            kf = self._keyframes[step]
            for i in range(NUM_MOTORS):
                if kf.targets[i] is not None:
                    targets[i + 1] = kf.targets[i]
        self._data_store.set_seq_targets(targets)

    def _on_upload_timeout(self):
        if self._upload_pending:
            self._set_status(
                f"Warning: no ACK for keyframe(s) {self._upload_pending}",
                color=THEME.red,
            )
            self._upload_pending = []
            self._start_after_upload = False
            self._update_button_states()
            self._abort_traverse("no upload ACK from the robot")
            self._finish_run(False, "no upload ACK from the robot")

    # ------------------------------------------------------------------ #
    #  Button state management                                             #
    # ------------------------------------------------------------------ #

    def _update_button_states(self):
        has_kf = bool(self._keyframes)
        uploading = bool(self._upload_pending)
        seq_active = self._robot_total > 0  # robot has a loaded sequence

        self._btn_save.setEnabled(has_kf)
        self._btn_save_as.setEnabled(has_kf)
        self._btn_send.setEnabled(has_kf and not uploading)
        self._btn_exit_seq.setEnabled(seq_active)
        self._btn_remove.setEnabled(has_kf)
        self._btn_insert.setEnabled(has_kf and self._table.currentRow() >= 0)
        self._btn_capture.setEnabled(has_kf)
        traversing = self._traverse_phase is not None
        idle = (
            not uploading
            and self._robot_state == 0
            and not traversing
            and self._run_label is None
        )
        self._btn_curb_height.setEnabled(idle)
        self._btn_curb_traverse.setText(
            "Cancel Curb Traverse" if traversing else "Measure Curb && Go"
        )
        self._btn_curb_traverse.setEnabled(traversing or idle)

        can_step = seq_active and self._robot_state == 0
        self._btn_step_fwd.setEnabled(
            can_step and (self._robot_step < self._robot_total - 1)
        )
        self._btn_step_bwd.setEnabled(can_step and (self._robot_step > 0))

        if self._uploaded:
            self._table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        else:
            self._table.setEditTriggers(
                QAbstractItemView.EditTrigger.DoubleClicked
                | QAbstractItemView.EditTrigger.EditKeyPressed
            )

        goto_idx = self._spin_step_goto.value()
        can_goto = (
            self._uploaded
            and self._robot_state == 0
            and 0 <= goto_idx < len(self._keyframes)
        )
        self._btn_step_goto.setEnabled(can_goto)

    # ------------------------------------------------------------------ #
    #  Status helpers                                                       #
    # ------------------------------------------------------------------ #

    def _set_status(self, text: str, color: str = ""):
        self._status_label.setText(text)
        c = color or THEME.subtext1
        self._status_label.setStyleSheet(
            f"color: {c}; font-size: {SIZES['font_small']}pt;"
            f" padding: 2px 4px; background-color: {THEME.mantle}; border-radius: 3px;"
        )
