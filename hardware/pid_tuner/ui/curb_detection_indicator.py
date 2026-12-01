"""
Curb detection indicator (display only).

Mirrors the ascend check in MEBot_control_node.curb_traverse_action_callback
(waiting for the user to hit the front caster on the curb):

    init_val = self.FC_loadcell
    while abs(init_val - self.FC_loadcell) < 35:

A curb is shown as detected while the FC load cell has moved at least
CURB_DETECT_FC_LOAD_DELTA from a baseline.  The baseline is the first reading
after connecting, or the reading when "Re-zero" is pressed.  This widget sends
nothing to the robot; it only emits detection_changed.
"""

from typing import Optional

from PyQt6.QtWidgets import QWidget, QHBoxLayout, QLabel, QPushButton
from PyQt6.QtCore import pyqtSignal, pyqtSlot

from .state_indicator import StateIndicatorDot
from .theme import THEME
from .scaling import SIZES
from ..data.data_store import DataStore

# Same threshold as MEBot_control_node.py line 867 (curb ascend)
CURB_DETECT_FC_LOAD_DELTA = 35.0


class CurbDetectionIndicator(QWidget):
    """Shows whether the FC load cell has moved enough to count as a curb."""

    detection_changed = pyqtSignal(bool)

    def __init__(self, data_store: DataStore, parent=None):
        super().__init__(parent)
        self._data_store = data_store
        self._baseline: Optional[float] = None
        self._detected = False

        layout = QHBoxLayout(self)
        layout.setContentsMargins(5, 2, 5, 2)
        layout.setSpacing(8)

        self._dot = StateIndicatorDot()
        layout.addWidget(self._dot)

        self._label = QLabel()
        layout.addWidget(self._label)

        self._detail = QLabel()
        self._detail.setStyleSheet(
            f"color: {THEME.subtext0}; font-size: {SIZES['font_small']}pt;"
        )
        layout.addWidget(self._detail)

        self._btn_rezero = QPushButton("Re-zero")
        self._btn_rezero.setToolTip(
            "Use the current FC load cell reading as the baseline (display only)"
        )
        self._btn_rezero.clicked.connect(self.rezero)
        layout.addWidget(self._btn_rezero)

        self._data_store.strain_gauge_updated.connect(self._update_display)
        self._show_no_data()

    @property
    def detected(self) -> bool:
        return self._detected

    @pyqtSlot(bool)
    def reset_baseline(self, _connected: bool = False):
        """Forget the baseline; the next reading becomes the new one."""
        self._baseline = None
        self._set_detected(False)
        self._show_no_data()

    def rezero(self):
        """Use the current reading as the baseline, like the node's init_val."""
        if self._baseline is None:
            return  # no data yet: the next reading becomes the baseline
        self._baseline = self._data_store.sg_fc_value
        self._update_display()

    def _set_detected(self, detected: bool):
        if detected != self._detected:
            self._detected = detected
            self.detection_changed.emit(detected)

    @pyqtSlot()
    def _update_display(self):
        value = self._data_store.sg_fc_value
        if self._baseline is None:
            self._baseline = value
        delta = abs(self._baseline - value)
        detected = delta >= CURB_DETECT_FC_LOAD_DELTA
        self._set_detected(detected)

        color = THEME.green if detected else THEME.overlay0
        self._dot.set_color(color)
        self._label.setText("Curb: DETECTED" if detected else "Curb: none")
        self._label.setStyleSheet(
            f"color: {color}; font-weight: bold; font-size: {SIZES['font_normal']}pt;"
        )
        self._detail.setText(
            f"FC Δ {delta:.1f} / {CURB_DETECT_FC_LOAD_DELTA:.0f}  "
            f"(base {self._baseline:.0f})"
        )

    def _show_no_data(self):
        self._dot.set_color(THEME.overlay0)
        self._label.setText("Curb: --")
        self._label.setStyleSheet(
            f"color: {THEME.overlay0}; font-weight: bold; font-size: {SIZES['font_normal']}pt;"
        )
        self._detail.setText("no FC load cell data")
