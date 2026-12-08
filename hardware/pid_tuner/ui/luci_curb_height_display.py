"""
LUCI curb height readout.

LuciCurbHeightMonitor calls get_curb_height() from the ROS driver's
line_fits_stream.py over and over in a background thread and emits each
result; LuciCurbHeightDisplay shows it in the top bar as the actual (sensor)
and offset curb heights, or "No curb detected".  The offset height is what
MEBot_control_node uses.  Nothing is sent to the robot.
"""

import threading

from PyQt6.QtWidgets import QWidget, QHBoxLayout, QLabel, QLineEdit
from PyQt6.QtCore import QObject, pyqtSignal, pyqtSlot

from ..utils.driver_modules import load_driver_module
from .theme import THEME
from .scaling import SIZES, scaled

DEFAULT_CHAIR_IP = "10.2.10.3"  # LUCI sensor server, same default as the driver
POLL_TIMEOUT_S = 1.5  # per measurement; no curb in view times out here
POLL_INTERVAL_S = 0.2


class LuciCurbHeightMonitor(QObject):
    """Polls get_curb_height() in a background thread."""

    # float: curb height [inch]; Exception: why there is no height
    updated = pyqtSignal(object)

    def __init__(self, ip: str = DEFAULT_CHAIR_IP, parent=None):
        super().__init__(parent)
        self._ip = ip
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

    def set_ip(self, ip: str):
        self._ip = ip.strip()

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
            ip = self._ip
            if not ip:
                self.updated.emit(ValueError("no LUCI sensor IP set"))
                self._stop.wait(1.0)
                continue
            try:
                result = self.line_fits_stream.get_curb_height(
                    ip, timeout_s=POLL_TIMEOUT_S
                )
            except Exception as e:
                result = e
            if not self._stop.is_set():
                self.updated.emit(result)
            self._stop.wait(POLL_INTERVAL_S)


class LuciCurbHeightDisplay(QWidget):
    """Top-bar readout: sensor IP and the latest curb height."""

    def __init__(self, monitor: LuciCurbHeightMonitor, parent=None):
        super().__init__(parent)
        self._monitor = monitor

        layout = QHBoxLayout(self)
        layout.setContentsMargins(5, 2, 5, 2)
        layout.setSpacing(6)

        layout.addWidget(QLabel("LUCI:"))

        self._ip_edit = QLineEdit(monitor.ip)
        self._ip_edit.setFixedWidth(scaled(95))
        self._ip_edit.setToolTip("LUCI sensor server IP (gRPC port 50051)")
        self._ip_edit.editingFinished.connect(
            lambda: self._monitor.set_ip(self._ip_edit.text())
        )
        layout.addWidget(self._ip_edit)

        self._label = QLabel()
        layout.addWidget(self._label)

        self._monitor.updated.connect(self._on_updated)
        self._show("Curb height: --", THEME.overlay0, "waiting for the first reading")

    @pyqtSlot(object)
    def _on_updated(self, result):
        if isinstance(result, (int, float)):
            # get_curb_height() returns the average minus the driver's offset
            offset_in = self._monitor.line_fits_stream.CURB_HEIGHT_OFFSET_IN
            self._show(
                f"Curb height: {result + offset_in:.2f} in actual, "
                f"{result:.2f} in offset",
                THEME.green,
                "Actual: average of 10 LUCI readings.  Offset: actual minus "
                f"{offset_in:g} in, the height the curb pose is solved for.",
            )
        else:
            self._show("No curb detected", THEME.overlay0, str(result))

    def _show(self, text: str, color: str, tooltip: str):
        self._label.setText(text)
        self._label.setToolTip(tooltip)
        self._label.setStyleSheet(
            f"color: {color}; font-weight: bold; font-size: {SIZES['font_normal']}pt;"
        )
