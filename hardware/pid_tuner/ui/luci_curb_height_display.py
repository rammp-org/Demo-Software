"""
LUCI curb height readout.

LuciCurbHeightMonitor calls get_curb_height() from the ROS driver's
line_fits_stream.py over and over in a background thread.
LuciCurbHeightDisplay shows, in the top bar:

    actual      the latest raw LUCI max height, as each reading arrives
    filtered    the average of the first 20 readings
    offset      filtered minus the driver's offset, the height
                MEBot_control_node solves the curb pose for

or "No curb detected".  Nothing is sent to the robot.

Given CurbFilterSettings, the monitor instead collects that many raw samples
and filters them itself (Curb Climb tab).
"""

import threading
import time
from typing import Optional

from PyQt6.QtWidgets import QWidget, QHBoxLayout, QLabel
from PyQt6.QtCore import QObject, QTimer, pyqtSignal, pyqtSlot

from ..utils.curb_filters import CurbFilterSettings, measure
from ..utils.driver_modules import load_driver_module
from .theme import THEME
from .scaling import SIZES

# LUCI sensor server (gRPC port 50051), same default as the driver
DEFAULT_CHAIR_IP = "10.2.10.3"
POLL_TIMEOUT_S = 3.0  # per measurement; no curb in view times out here
POLL_INTERVAL_S = 0.2
ACTUAL_STALE_S = 1.0  # show "--" once no raw reading has arrived for this long


class LuciCurbHeightMonitor(QObject):
    """Polls get_curb_height() in a background thread."""

    # float: offset curb height [inch] (CurbMeasurement when settings are
    # given); Exception: why there is no height
    updated = pyqtSignal(object)
    # each raw max height [inch] as it arrives
    raw_sample = pyqtSignal(float)

    def __init__(
        self,
        ip: str = DEFAULT_CHAIR_IP,
        settings: Optional[CurbFilterSettings] = None,
        parent=None,
    ):
        super().__init__(parent)
        self._ip = ip
        self._settings = settings
        self._stop = threading.Event()
        self._thread = None
        # Load on the GUI thread, before the poll thread starts
        try:
            self.line_fits_stream = load_driver_module("line_fits_stream")
            self.load_error = None
        except Exception as e:
            self.line_fits_stream = None
            self.load_error = e

    @property
    def ip(self) -> str:
        return self._ip

    def set_settings(self, settings: CurbFilterSettings):
        """Used from the next measurement on (settings are immutable)."""
        self._settings = settings

    def start(self):
        if self._thread is None:
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()

    def stop(self):
        self._stop.set()

    def _run(self):
        while not self._stop.is_set():
            if self.line_fits_stream is None:
                self.updated.emit(self.load_error)
                self._stop.wait(5.0)
                continue
            settings = self._settings
            try:
                if settings is None:
                    result = self.line_fits_stream.get_curb_height(
                        self._ip,
                        timeout_s=POLL_TIMEOUT_S,
                        on_sample=self.raw_sample.emit,
                    )
                else:
                    samples = self.line_fits_stream.collect_max_heights(
                        self._ip,
                        settings.num_samples,
                        timeout_s=settings.timeout_s,
                        on_sample=self.raw_sample.emit,
                    )
                    result = measure(samples, settings)
            except Exception as e:
                result = e
            if not self._stop.is_set():
                self.updated.emit(result)
            self._stop.wait(POLL_INTERVAL_S)


class LuciCurbHeightDisplay(QWidget):
    """Top-bar readout: the actual, filtered and offset curb heights."""

    def __init__(self, monitor: LuciCurbHeightMonitor, parent=None):
        super().__init__(parent)
        self._monitor = monitor

        layout = QHBoxLayout(self)
        layout.setContentsMargins(5, 2, 5, 2)
        layout.setSpacing(6)

        luci_label = QLabel("LUCI:")
        luci_label.setToolTip(f"LUCI sensor server {monitor.ip}:50051")
        layout.addWidget(luci_label)

        self._actual_label = QLabel()
        self._actual_label.setToolTip(
            "Actual: the latest raw LUCI max height, unfiltered"
        )
        self._actual_label.setStyleSheet(
            f"color: {THEME.text}; font-size: {SIZES['font_normal']}pt;"
        )
        layout.addWidget(self._actual_label)

        self._label = QLabel()
        layout.addWidget(self._label)

        self._last_raw_time = 0.0
        self._stale_timer = QTimer(self)
        self._stale_timer.timeout.connect(self._check_stale)
        self._stale_timer.start(250)

        self._monitor.raw_sample.connect(self._on_raw_sample)
        self._monitor.updated.connect(self._on_updated)
        self._actual_label.setText("actual --")
        self._show("| filtered --", THEME.overlay0, "waiting for the first reading")

    @pyqtSlot(float)
    def _on_raw_sample(self, height_in: float):
        self._last_raw_time = time.monotonic()
        self._actual_label.setText(f"actual {height_in:.2f} in")

    def _check_stale(self):
        if time.monotonic() - self._last_raw_time > ACTUAL_STALE_S:
            self._actual_label.setText("actual --")

    @pyqtSlot(object)
    def _on_updated(self, result):
        if isinstance(result, (int, float)):
            # get_curb_height() returns the filtered average minus the offset
            offset_in = self._monitor.line_fits_stream.CURB_HEIGHT_OFFSET_IN
            self._show(
                f"| filtered {result + offset_in:.2f} in | offset {result:.2f} in",
                THEME.green,
                f"Filtered: average of the first "
                f"{self._monitor.line_fits_stream.CURB_HEIGHT_SAMPLES} readings.  "
                f"Offset: filtered minus {offset_in:g} in, the height the curb "
                "pose is solved for.",
            )
        else:
            self._show("| No curb detected", THEME.overlay0, str(result))

    def _show(self, text: str, color: str, tooltip: str):
        self._label.setText(text)
        self._label.setToolTip(tooltip)
        self._label.setStyleSheet(
            f"color: {color}; font-weight: bold; font-size: {SIZES['font_normal']}pt;"
        )
