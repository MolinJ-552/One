import ctypes
import os
import sys
import threading
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

from PyQt6 import QtCore, QtWidgets

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

import matplotlib
import numpy as np
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure

matplotlib.use("QtAgg")

DARK_STYLE = """
QMainWindow {
    background-color: #1e1e1e;
}
QWidget {
    background-color: #1e1e1e;
    color: #d4d4d4;
    font-family: 'Segoe UI', Arial;
    font-size: 10pt;
}
QGroupBox {
    border: 1px solid #3e3e42;
    border-radius: 6px;
    margin-top: 1.2em;
    padding-top: 10px;
    font-weight: bold;
    color: #569cd6;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 3px 0 3px;
}
QPushButton {
    background-color: #333333;
    border: 1px solid #454545;
    border-radius: 4px;
    padding: 5px 15px;
    min-height: 20px;
}
QPushButton:hover {
    background-color: #454545;
    border: 1px solid #569cd6;
}
QPushButton:pressed {
    background-color: #2d2d2d;
}
QPushButton:disabled {
    color: #666666;
    background-color: #252526;
}
QLineEdit, QSpinBox, QComboBox {
    background-color: #2d2d2d;
    border: 1px solid #3e3e42;
    border-radius: 3px;
    padding: 3px;
    selection-background-color: #264f78;
}
QPlainTextEdit {
    background-color: #1e1e1e;
    border: 1px solid #3e3e42;
    font-family: 'Consolas', monospace;
    font-size: 9pt;
}
QStatusBar {
    background-color: #007acc;
    color: white;
}
QLabel#StatsLabel {
    color: #4ec9b0;
    font-weight: bold;
}
"""


FRAME_SIZE_DEFAULT = 32256
TAIL_MARKER = 0x0D0A0000
SAMPLE_DATA_BYTES = FRAME_SIZE_DEFAULT - 8
SAMPLE_COUNT_DEFAULT = SAMPLE_DATA_BYTES // 2
READ_BUFFER_DEFAULT = 40960

import platform

def get_default_dll_path():
    # Detect Python bitness and suggest the appropriate DLL
    is_64bit = platform.architecture()[0] == '64bit'
    if is_64bit:
        return r"C:\Users\TEST03\Desktop\HC32F460\CH346DRV\CH346DRV\Driver\CH346DLL64.dll"
    else:
        return r"C:\Users\TEST03\Desktop\HC32F460\CH346DRV\CH346DRV\Driver\CH346DLL.dll"

DEFAULT_DLL_PATH = get_default_dll_path()


class CH346Error(RuntimeError):
    pass


class CH346Device:
    def __init__(self, dll_path: str):
        self.dll_path = Path(dll_path)
        self.dll = None
        self.index = None

    def load(self) -> None:
        if not self.dll_path.exists():
            raise CH346Error(f"DLL not found: {self.dll_path}")

        os.add_dll_directory(str(self.dll_path.parent))
        self.dll = ctypes.WinDLL(str(self.dll_path))

        self.dll.CH346GetDeviceName.argtypes = [ctypes.c_ulong]
        self.dll.CH346GetDeviceName.restype = ctypes.c_void_p

        self.dll.CH346OpenDevice.argtypes = [ctypes.c_ulong]
        self.dll.CH346OpenDevice.restype = ctypes.c_void_p

        self.dll.CH346CloseDevice.argtypes = [ctypes.c_ulong]
        self.dll.CH346CloseDevice.restype = None

        self.dll.CH346SetTimeout.argtypes = [
            ctypes.c_ulong,
            ctypes.c_ulong,
            ctypes.c_ulong,
        ]
        self.dll.CH346SetTimeout.restype = ctypes.c_int

        self.dll.CH346SetBufUpload.argtypes = [
            ctypes.c_ulong,
            ctypes.c_ulong,
            ctypes.c_ulong,
        ]
        self.dll.CH346SetBufUpload.restype = ctypes.c_int

        self.dll.CH346ClearBufUpload.argtypes = [ctypes.c_ulong]
        self.dll.CH346ClearBufUpload.restype = ctypes.c_int

        self.dll.CH346ReadData.argtypes = [
            ctypes.c_ulong,
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_ulong),
        ]
        self.dll.CH346ReadData.restype = ctypes.c_int

        self.dll.CH346AbortRead.argtypes = [ctypes.c_ulong]
        self.dll.CH346AbortRead.restype = ctypes.c_int

    def enumerate_devices(self) -> list[tuple[int, str]]:
        if self.dll is None:
            self.load()

        items = []
        for index in range(16):
            ptr = self.dll.CH346GetDeviceName(index)
            if not ptr:
                break
            name = ctypes.string_at(ptr).decode("mbcs", errors="replace")
            if name:
                items.append((index, name))
        return items

    def open(
        self, index: int, read_timeout_ms: int = 200, write_timeout_ms: int = 200
    ) -> None:
        if self.dll is None:
            self.load()

        handle = self.dll.CH346OpenDevice(index)
        if not handle:
            raise CH346Error(f"Failed to open CH346 device index {index}")

        if not self.dll.CH346SetTimeout(index, write_timeout_ms, read_timeout_ms):
            self.dll.CH346CloseDevice(index)
            raise CH346Error("Failed to set USB read/write timeout")

        self.index = index

    def enable_upload_buffer(self, packet_size: int) -> None:
        if self.index is None:
            raise CH346Error("Device is not open")
        if not self.dll.CH346SetBufUpload(self.index, 1, packet_size):
            raise CH346Error("Failed to enable CH346 upload buffer mode")

    def disable_upload_buffer(self) -> None:
        if self.index is None:
            return
        self.dll.CH346SetBufUpload(self.index, 0, 0)

    def clear_upload_buffer(self) -> None:
        if self.index is None:
            return
        self.dll.CH346ClearBufUpload(self.index)

    def read(self, size: int) -> bytes:
        if self.index is None:
            raise CH346Error("Device is not open")

        buf = (ctypes.c_ubyte * size)()
        length = ctypes.c_ulong(size)
        ok = self.dll.CH346ReadData(self.index, ctypes.byref(buf), ctypes.byref(length))
        if not ok:
            return b""
        return bytes(buf[: length.value])

    def abort_read(self) -> None:
        if self.index is None:
            return
        self.dll.CH346AbortRead(self.index)

    def close(self) -> None:
        if self.index is None or self.dll is None:
            return
        self.disable_upload_buffer()
        self.dll.CH346CloseDevice(self.index)
        self.index = None


@dataclass
class FrameInfo:
    number: int
    tail: int
    tail_ok: bool
    sample_count: int
    min_sample: int
    max_sample: int
    first_samples: list[int]
    raw_size: int


def parse_frame(frame_bytes: bytes) -> FrameInfo:
    if len(frame_bytes) < 8:
        raise ValueError("Frame is shorter than trailer")

    payload = frame_bytes[:-8]
    frame_number = int.from_bytes(frame_bytes[-8:-4], "little", signed=False)
    tail = int.from_bytes(frame_bytes[-4:], "little", signed=False)
    tail_ok = tail == TAIL_MARKER

    samples_mv = memoryview(payload)
    if len(samples_mv) % 2:
        samples_mv = samples_mv[:-1]
    samples = samples_mv.cast("H")

    if len(samples):
        min_sample = min(samples)
        max_sample = max(samples)
        first_samples = [int(value) for value in samples[:16]]
    else:
        min_sample = 0
        max_sample = 0
        first_samples = []

    return FrameInfo(
        number=frame_number,
        tail=tail,
        tail_ok=tail_ok,
        sample_count=len(samples),
        min_sample=min_sample,
        max_sample=max_sample,
        first_samples=first_samples,
        raw_size=len(frame_bytes),
    )


class ReaderWorker(QtCore.QObject):
    log = QtCore.pyqtSignal(str)
    stats = QtCore.pyqtSignal(dict)
    frame_received = QtCore.pyqtSignal(object)
    finished = QtCore.pyqtSignal()

    def __init__(
        self,
        device: CH346Device,
        frame_size: int,
        read_size: int,
        save_path: str,
        use_upload_buffer: bool,
    ):
        super().__init__()
        self.device = device
        self.frame_size = frame_size
        self.read_size = read_size
        self.save_path = save_path.strip()
        self.use_upload_buffer = use_upload_buffer
        self._stop_event = threading.Event()
        self._bytes_total = 0
        self._frames_total = 0
        self._tail_errors = 0

    @QtCore.pyqtSlot()
    def run(self) -> None:
        save_file = None
        buffer = bytearray()

        try:
            if self.use_upload_buffer:
                self.device.enable_upload_buffer(self.read_size)
                self.log.emit(
                    f"CH346 upload buffer enabled, packet size={self.read_size}"
                )
            else:
                self.device.clear_upload_buffer()

            if self.save_path:
                save_file = open(self.save_path, "wb")
                self.log.emit(f"Saving raw stream to {self.save_path}")

            self.log.emit("Read thread started")
            while not self._stop_event.is_set():
                chunk = self.device.read(self.read_size)
                if not chunk:
                    continue

                self._bytes_total += len(chunk)
                if save_file is not None:
                    save_file.write(chunk)

                buffer.extend(chunk)

                while len(buffer) >= self.frame_size:
                    frame = bytes(buffer[: self.frame_size])
                    del buffer[: self.frame_size]

                    info = parse_frame(frame)
                    self._frames_total += 1
                    if not info.tail_ok:
                        self._tail_errors += 1

                    self.frame_received.emit(info)
                    self.stats.emit(
                        {
                            "bytes_total": self._bytes_total,
                            "frames_total": self._frames_total,
                            "tail_errors": self._tail_errors,
                            "buffered_bytes": len(buffer),
                        }
                    )

        except Exception as exc:
            self.log.emit(f"Reader error: {exc}")
        finally:
            if save_file is not None:
                save_file.flush()
                save_file.close()

            if self.use_upload_buffer:
                self.device.disable_upload_buffer()

            self.log.emit("Read thread stopped")
            self.finished.emit()

    def stop(self) -> None:
        self._stop_event.set()
        self.device.abort_read()


class SerialMonitor(QtCore.QObject):
    line_received = QtCore.pyqtSignal(str)
    status_changed = QtCore.pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self._serial = None
        self._timer = QtCore.QTimer(self)
        self._timer.setInterval(50)
        self._timer.timeout.connect(self._poll)
        self._buffer = bytearray()

    def open(self, port_name: str, baudrate: int = 115200) -> None:
        if serial is None:
            raise RuntimeError("pyserial is not installed")

        self.close()
        self._serial = serial.Serial(port_name, baudrate=baudrate, timeout=0)
        self._buffer.clear()
        self._timer.start()
        self.status_changed.emit(f"Serial connected: {port_name} @ {baudrate}")

    def close(self) -> None:
        self._timer.stop()
        if self._serial is not None:
            port_name = self._serial.port
            self._serial.close()
            self._serial = None
            self.status_changed.emit(f"Serial disconnected: {port_name}")

    def is_open(self) -> bool:
        return self._serial is not None and self._serial.is_open

    def send(self, data: bytes) -> None:
        if not self.is_open():
            raise RuntimeError("Serial port is not open")
        self._serial.write(data)
        self._serial.flush()

    def _poll(self) -> None:
        if not self.is_open():
            return

        waiting = self._serial.in_waiting
        if waiting <= 0:
            return

        data = self._serial.read(waiting)
        if not data:
            return

        self._buffer.extend(data)
        while True:
            newline_index = self._buffer.find(b"\n")
            if newline_index < 0:
                break
            raw_line = self._buffer[: newline_index + 1]
            del self._buffer[: newline_index + 1]
            text = raw_line.decode("utf-8", errors="replace").rstrip()
            if text:
                self.line_received.emit(text)


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("CH346 FIFO Host")
        self.resize(980, 760)

        self.device = None
        self.reader_thread = None
        self.reader_worker = None
        self.serial_monitor = SerialMonitor()
        self.serial_monitor.line_received.connect(self.on_serial_line)
        self.serial_monitor.status_changed.connect(self.log)

        self._build_ui()
        self.refresh_devices()
        self.refresh_serial_ports()

    def _build_ui(self) -> None:
        self.setStyleSheet(DARK_STYLE)
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        main_layout = QtWidgets.QHBoxLayout(central)

        # Left Panel: Controls
        left_panel = QtWidgets.QWidget()
        left_panel.setFixedWidth(350)
        controls_layout = QtWidgets.QVBoxLayout(left_panel)
        main_layout.addWidget(left_panel)

        # 1. Hardware Interface Group
        hw_group = QtWidgets.QGroupBox("Device Connectivity")
        hw_form = QtWidgets.QFormLayout()
        
        self.dll_path_edit = QtWidgets.QLineEdit(DEFAULT_DLL_PATH)
        dll_row = QtWidgets.QHBoxLayout()
        dll_row.addWidget(self.dll_path_edit)
        dll_browse = QtWidgets.QPushButton("...")
        dll_browse.setFixedWidth(30)
        dll_browse.clicked.connect(self.pick_dll)
        dll_row.addWidget(dll_browse)
        hw_form.addRow("CH346 DLL:", self._wrap_layout(dll_row))

        self.device_combo = QtWidgets.QComboBox()
        hw_form.addRow("Device:", self.device_combo)
        
        btn_row = QtWidgets.QHBoxLayout()
        self.refresh_button = QtWidgets.QPushButton("Refresh")
        self.refresh_button.clicked.connect(self.refresh_devices)
        self.connect_button = QtWidgets.QPushButton("Connect")
        self.connect_button.clicked.connect(self.connect_device)
        self.disconnect_button = QtWidgets.QPushButton("Disconnect")
        self.disconnect_button.setEnabled(False)
        self.disconnect_button.clicked.connect(self.disconnect_device)
        btn_row.addWidget(self.refresh_button)
        btn_row.addWidget(self.connect_button)
        btn_row.addWidget(self.disconnect_button)
        hw_form.addRow(btn_row)
        hw_group.setLayout(hw_form)
        controls_layout.addWidget(hw_group)

        # 2. Acquisition Parameters
        param_group = QtWidgets.QGroupBox("Capture Parameters")
        param_form = QtWidgets.QFormLayout()
        
        self.frame_size_spin = QtWidgets.QSpinBox()
        self.frame_size_spin.setRange(64, 4 * 1024 * 1024)
        self.frame_size_spin.setValue(FRAME_SIZE_DEFAULT)
        param_form.addRow("Frame Size:", self.frame_size_spin)

        self.read_size_spin = QtWidgets.QSpinBox()
        self.read_size_spin.setRange(64, 4 * 1024 * 1024)
        self.read_size_spin.setSingleStep(512)
        self.read_size_spin.setValue(READ_BUFFER_DEFAULT)
        param_form.addRow("Read Chunk:", self.read_size_spin)

        self.use_upload_buffer_check = QtWidgets.QCheckBox("Direct Upload Mode")
        self.use_upload_buffer_check.setChecked(True)
        param_form.addRow("", self.use_upload_buffer_check)

        self.save_path_edit = QtWidgets.QLineEdit(str(Path.cwd() / "capture.bin"))
        save_row = QtWidgets.QHBoxLayout()
        save_row.addWidget(self.save_path_edit)
        save_browse = QtWidgets.QPushButton("...")
        save_browse.setFixedWidth(30)
        save_browse.clicked.connect(self.pick_save_file)
        save_row.addWidget(save_browse)
        param_form.addRow("Save To:", self._wrap_layout(save_row))
        
        acq_btns = QtWidgets.QHBoxLayout()
        self.start_button = QtWidgets.QPushButton("START")
        self.start_button.setStyleSheet("font-weight: bold; color: #4ec9b0;")
        self.start_button.clicked.connect(self.start_reading)
        self.start_button.setEnabled(False)
        self.stop_button = QtWidgets.QPushButton("STOP")
        self.stop_button.setStyleSheet("font-weight: bold; color: #f48771;")
        self.stop_button.clicked.connect(self.stop_reading)
        self.stop_button.setEnabled(False)
        acq_btns.addWidget(self.start_button)
        acq_btns.addWidget(self.stop_button)
        param_form.addRow(acq_btns)
        
        param_group.setLayout(param_form)
        controls_layout.addWidget(param_group)

        # 3. UART Terminal
        uart_group = QtWidgets.QGroupBox("UART Control")
        uart_form = QtWidgets.QFormLayout()
        
        self.serial_combo = QtWidgets.QComboBox()
        uart_row = QtWidgets.QHBoxLayout()
        uart_row.addWidget(self.serial_combo, 1)
        serial_refresh = QtWidgets.QPushButton("↻")
        serial_refresh.setFixedWidth(30)
        serial_refresh.clicked.connect(self.refresh_serial_ports)
        uart_row.addWidget(serial_refresh)
        self.serial_connect_button = QtWidgets.QPushButton("Open")
        self.serial_connect_button.clicked.connect(self.toggle_serial)
        uart_row.addWidget(self.serial_connect_button)
        uart_form.addRow("Port:", self._wrap_layout(uart_row))

        cmd_row = QtWidgets.QHBoxLayout()
        self.frame_count_spin = QtWidgets.QSpinBox()
        self.frame_count_spin.setRange(1, 1000000)
        self.frame_count_spin.setValue(1)
        cmd_row.addWidget(QtWidgets.QLabel("Cnt:"))
        cmd_row.addWidget(self.frame_count_spin)
        
        self.send_rd_button = QtWidgets.QPushButton("RD")
        self.send_rd_button.clicked.connect(self.send_readout_command)
        self.send_rc_button = QtWidgets.QPushButton("RC")
        self.send_rc_button.clicked.connect(self.send_record_command)
        cmd_row.addWidget(self.send_rd_button)
        cmd_row.addWidget(self.send_rc_button)
        uart_form.addRow("Cmd:", self._wrap_layout(cmd_row))
        
        uart_group.setLayout(uart_form)
        controls_layout.addWidget(uart_group)
        
        # Stats & Logs controls
        controls_layout.addStretch(1)
        self.timestamp_check = QtWidgets.QCheckBox("Show timestamps")
        self.timestamp_check.setChecked(True)
        controls_layout.addWidget(self.timestamp_check)
        self.clear_log_button = QtWidgets.QPushButton("Clear Logs")
        self.clear_log_button.clicked.connect(self.clear_logs)
        controls_layout.addWidget(self.clear_log_button)

        # Right Panel: Plot and Logs (Stacked)
        right_panel = QtWidgets.QWidget()
        right_layout = QtWidgets.QVBoxLayout(right_panel)
        main_layout.addWidget(right_panel, 1)

        self.right_stack = QtWidgets.QStackedWidget()
        right_layout.addWidget(self.right_stack)

        # Page 0: Plot Area
        self.plot_page = QtWidgets.QWidget()
        plot_page_layout = QtWidgets.QVBoxLayout(self.plot_page)
        plot_group = QtWidgets.QGroupBox("Waveform Preview")
        plot_layout = QtWidgets.QVBoxLayout()
        self.canvas = FigureCanvas(Figure(figsize=(5, 3), dpi=100, facecolor="#1e1e1e"))
        self.ax = self.canvas.figure.add_subplot(111)
        self.ax.set_facecolor("#1e1e1e")
        self.ax.tick_params(colors='#d4d4d4')
        for spine in self.ax.spines.values():
            spine.set_color('#3e3e42')
        self.ax.grid(True, color='#333333', linestyle='--')
        plot_layout.addWidget(self.canvas)
        plot_group.setLayout(plot_layout)
        plot_page_layout.addWidget(plot_group)
        self.right_stack.addWidget(self.plot_page)

        # Page 1: Logs Area
        self.log_page = QtWidgets.QWidget()
        log_page_layout = QtWidgets.QVBoxLayout(self.log_page)
        log_group = QtWidgets.QGroupBox("System Terminal & Logs")
        log_layout = QtWidgets.QVBoxLayout()
        self.log_view = QtWidgets.QPlainTextEdit()
        self.log_view.setReadOnly(True)
        log_layout.addWidget(self.log_view)
        log_group.setLayout(log_layout)
        log_page_layout.addWidget(log_group)
        self.right_stack.addWidget(self.log_page)

        # Add Switch View Button to Control Panel (re-inserting into controls_layout before stretch)
        self.view_switch_btn = QtWidgets.QPushButton("🔍 Switch to Logs View")
        self.view_switch_btn.setStyleSheet("font-weight: bold; background-color: #264f78; color: white;")
        self.view_switch_btn.clicked.connect(self.switch_view)
        # Find the right place to put it: after UART Control
        controls_layout.insertWidget(controls_layout.indexOf(uart_group) + 1, self.view_switch_btn)

        # Status Bar
        self.status_bar = QtWidgets.QStatusBar()
        self.setStatusBar(self.status_bar)
        self.status_label = QtWidgets.QLabel("Status: IDLE")
        self.status_bar.addWidget(self.status_label)
        
        self.stats_label = QtWidgets.QLabel("Ready")
        self.stats_label.setObjectName("StatsLabel")
        self.status_bar.addPermanentWidget(self.stats_label)

    def switch_view(self) -> None:
        new_index = (self.right_stack.currentIndex() + 1) % 2
        self.right_stack.setCurrentIndex(new_index)
        
        if new_index == 0:
            self.view_switch_btn.setText("🔍 Switch to Logs View")
        else:
            self.view_switch_btn.setText("📈 Switch to Waveform")

    def _wrap_layout(self, layout: QtWidgets.QLayout) -> QtWidgets.QWidget:
        widget = QtWidgets.QWidget()
        widget.setLayout(layout)
        return widget

    def log(self, message: str) -> None:
        if self.timestamp_check.isChecked():
            timestamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
            self.log_view.appendPlainText(f"[{timestamp}] {message}")
        else:
            self.log_view.appendPlainText(message)

    def clear_logs(self) -> None:
        self.log_view.clear()

    def pick_dll(self) -> None:
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Select CH346 DLL", self.dll_path_edit.text(), "DLL Files (*.dll)"
        )
        if path:
            self.dll_path_edit.setText(path)

    def pick_save_file(self) -> None:
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self,
            "Select output file",
            self.save_path_edit.text(),
            "Binary Files (*.bin);;All Files (*)",
        )
        if path:
            self.save_path_edit.setText(path)

    def refresh_devices(self) -> None:
        self.device_combo.clear()
        try:
            probe = CH346Device(self.dll_path_edit.text().strip())
            devices = probe.enumerate_devices()
        except Exception as exc:
            self.log(f"Device enumeration failed: {exc}")
            self.status_label.setText("Enumeration failed")
            return

        if not devices:
            self.device_combo.addItem("No CH346 device found", -1)
            return

        for index, name in devices:
            self.device_combo.addItem(f"[{index}] {name}", index)

    def refresh_serial_ports(self) -> None:
        self.serial_combo.clear()
        self.serial_combo.addItem("Disabled", "")
        if serial is None:
            self.serial_combo.addItem("pyserial not installed", "")
            return

        for port in serial.tools.list_ports.comports():
            label = f"{port.device} - {port.description}"
            self.serial_combo.addItem(label, port.device)

    def toggle_serial(self) -> None:
        if self.serial_monitor.is_open():
            self.serial_monitor.close()
            self.serial_connect_button.setText("Open UART")
            return

        port_name = self.serial_combo.currentData()
        if not port_name:
            self.log("No serial port selected")
            return

        try:
            self.serial_monitor.open(port_name, 115200)
            self.serial_connect_button.setText("Close UART")
        except Exception as exc:
            self.log(f"Failed to open serial port: {exc}")

    def ensure_serial_open(self) -> bool:
        if self.serial_monitor.is_open():
            return True
        self.log("Serial port is not open")
        return False

    def connect_device(self) -> None:
        index = self.device_combo.currentData()
        if index is None or index < 0:
            self.log("No valid CH346 device selected")
            return

        try:
            self.device = CH346Device(self.dll_path_edit.text().strip())
            self.device.open(index)
        except Exception as exc:
            self.device = None
            self.status_label.setText("Connect failed")
            self.log(f"Connect failed: {exc}")
            return

        self.status_label.setText(f"Connected to device index {index}")
        self.log(f"Connected to CH346 device index {index}")
        self.connect_button.setEnabled(False)
        self.disconnect_button.setEnabled(True)
        self.start_button.setEnabled(True)

    def disconnect_device(self) -> None:
        self.stop_reading()
        if self.device is not None:
            self.device.close()
            self.device = None
        self.status_label.setText("Disconnected")
        self.log("Disconnected from CH346")
        self.connect_button.setEnabled(True)
        self.disconnect_button.setEnabled(False)
        self.start_button.setEnabled(False)

    def send_readout_command(self) -> None:
        if not self.ensure_serial_open():
            return

        frame_count = self.frame_count_spin.value()
        payload = b"RD" + frame_count.to_bytes(4, "little", signed=False)
        try:
            self.serial_monitor.send(payload)
            self.log(f"TX UART: RD frames={frame_count}")
        except Exception as exc:
            self.log(f"Failed to send RD command: {exc}")

    def send_record_command(self) -> None:
        if not self.ensure_serial_open():
            return

        try:
            self.serial_monitor.send(b"RC")
            self.log("TX UART: RC")
        except Exception as exc:
            self.log(f"Failed to send RC command: {exc}")

    def on_serial_line(self, line: str) -> None:
        self.log(f"UART RX: {line}")

    def start_reading(self) -> None:
        if self.device is None:
            self.log("Connect the CH346 device first")
            return
        if self.reader_thread is not None:
            self.log("Read is already running")
            return

        save_path = self.save_path_edit.text().strip()
        if save_path:
            save_dir = Path(save_path).parent
            save_dir.mkdir(parents=True, exist_ok=True)

        self.reader_thread = QtCore.QThread(self)
        self.reader_worker = ReaderWorker(
            device=self.device,
            frame_size=self.frame_size_spin.value(),
            read_size=self.read_size_spin.value(),
            save_path=save_path,
            use_upload_buffer=self.use_upload_buffer_check.isChecked(),
        )
        self.reader_worker.moveToThread(self.reader_thread)

        self.reader_thread.started.connect(self.reader_worker.run)
        self.reader_worker.log.connect(self.log)
        self.reader_worker.stats.connect(self.update_stats)
        self.reader_worker.frame_received.connect(self.show_frame)
        self.reader_worker.finished.connect(self.reader_thread.quit)
        self.reader_worker.finished.connect(self.reader_worker.deleteLater)
        self.reader_thread.finished.connect(self._reading_finished)
        self.reader_thread.finished.connect(self.reader_thread.deleteLater)

        self.start_button.setEnabled(False)
        self.stop_button.setEnabled(True)
        self.reader_thread.start()

    def stop_reading(self) -> None:
        if self.reader_worker is None:
            return
        self.reader_worker.stop()

    def _reading_finished(self) -> None:
        self.reader_thread = None
        self.reader_worker = None
        self.stop_button.setEnabled(False)
        self.start_button.setEnabled(self.device is not None)

    def update_stats(self, stats: dict) -> None:
        self.stats_label.setText(
            "Bytes: {bytes_total} | Frames: {frames_total} | Tail errors: {tail_errors} | Buffered: {buffered_bytes}".format(
                **stats
            )
        )

    def show_frame(self, info: FrameInfo) -> None:
        if not info.first_samples:
            return

        self.ax.clear()
        self.ax.set_facecolor("#1e1e1e")
        self.ax.grid(True, color='#333333', linestyle='--')
        
        y = np.array(info.first_samples)
        x = np.arange(len(y))
        
        self.ax.plot(x, y, color='#4ec9b0', linewidth=2, marker='o', markersize=4, markerfacecolor='#569cd6')
        self.ax.set_title(f"Frame #{info.number} | Samples: {info.sample_count}", color='#d4d4d4', fontsize=10)
        self.ax.set_ylim(0, 65535 if max(y) > 4095 else 4095) # Auto-scale for 12-bit or 16-bit
        self.ax.tick_params(colors='#d4d4d4', labelsize=8)
        
        self.canvas.draw()

    def closeEvent(self, event) -> None:
        self.disconnect_device()
        self.serial_monitor.close()
        super().closeEvent(event)


def main() -> int:
    app = QtWidgets.QApplication(sys.argv)
    window = MainWindow()
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
