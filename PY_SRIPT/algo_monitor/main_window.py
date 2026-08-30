import json
import math
import sys
from pathlib import Path

import pyqtgraph as pg

from config import (
    BAUD_RATE,
    CHANNEL_COUNT,
    DEFAULT_HISTORY_LENGTH,
    GUI_REFRESH_HZ,
    MAX_HISTORY_LENGTH,
    MIN_HISTORY_LENGTH,
    OUTPUT_MODE_DEBUG,
    OUTPUT_MODE_RUN,
    TARGET_PORT_NAME,
)
from data_buffer import AlgoDataBuffer
from data_recorder import SerialDataRecorder
from dfu_upgrade import DfuUpgradeThread, parse_cyacd2, resolve_dfu_image_path
from motor_control_widget import MotorControlWidget
from qt_compat import QtCore, QtGui, QtWidgets, Slot
from run_force_widget import RunForceWidget
from serial_ports import SerialPortScanner
from serial_reader import SerialReaderThread


FIRMWARE_RELATIVE_PATH = (
    Path("build")
    / "UART"
    / "APP_CY8CPROTO-041TP"
    / "Debug"
    / "mtb-example-psoc4-msclp-finger.hex"
)


def display_config_path():
    return Path(__file__).resolve().with_name("display_config.json")


def find_default_firmware_path():
    search_starts = [Path.cwd(), Path(sys.executable).resolve().parent, Path(__file__).resolve().parent]
    checked_roots = set()
    for start in search_starts:
        for root in (start, *start.parents):
            if root in checked_roots:
                continue
            checked_roots.add(root)
            candidate = root / FIRMWARE_RELATIVE_PATH
            if candidate.exists():
                return candidate

    return Path(__file__).resolve().parents[2] / FIRMWARE_RELATIVE_PATH


DEFAULT_FIRMWARE_PATH = find_default_firmware_path()


class NoWheelViewBox(pg.ViewBox):
    """保留鼠标拖动功能，但忽略滚轮缩放。"""

    def wheelEvent(self, event, axis=None):
        event.ignore()


class ForceVectorWidget(QtWidgets.QWidget):
    def __init__(self, title="3D Force Detail", parent=None):
        super().__init__(parent)
        self._title = title
        self._theta = 0.0
        self._force = 0.0
        self._normal_force = 0.0
        self._confidence = 0.0
        self._cop_x = 0.0
        self._cop_y = 0.0
        self._diff_x = 0.0
        self._diff_y = 0.0
        self._force_x = 0.0
        self._force_y = 0.0
        self._pressures = [0.0, 0.0, 0.0, 0.0]
        self._confidence_threshold = 0.1
        self._length_scale = 2.0
        self._peak_force = 1.0
        self.setMinimumSize(360, 440)
        preferred = getattr(QtWidgets.QSizePolicy, "Preferred", QtWidgets.QSizePolicy.Policy.Preferred)
        expanding = getattr(QtWidgets.QSizePolicy, "Expanding", QtWidgets.QSizePolicy.Policy.Expanding)
        self.setSizePolicy(preferred, expanding)

    def set_vector(self, vector):
        if vector is None:
            self._theta = 0.0
            self._force = 0.0
            self._normal_force = 0.0
            self._confidence = 0.0
            self._cop_x = 0.0
            self._cop_y = 0.0
            self._diff_x = 0.0
            self._diff_y = 0.0
            self._force_x = 0.0
            self._force_y = 0.0
            self._pressures = [0.0, 0.0, 0.0, 0.0]
        else:
            self._theta = float(vector["theta"])
            self._force = max(0.0, float(vector["tangential_force"]))
            self._normal_force = max(0.0, float(vector["normal_force"]))
            self._confidence = max(0.0, min(1.0, float(vector["confidence"])))
            self._cop_x = max(-1.0, min(1.0, float(vector["cop_x"])))
            self._cop_y = max(-1.0, min(1.0, float(vector["cop_y"])))
            self._diff_x = float(vector["diff_x"])
            self._diff_y = float(vector["diff_y"])
            self._force_x = float(vector["force_x"])
            self._force_y = float(vector["force_y"])
            self._pressures = [
                max(0.0, float(vector["p00"])),
                max(0.0, float(vector["p10"])),
                max(0.0, float(vector["p01"])),
                max(0.0, float(vector["p11"])),
            ]
            self._peak_force = max(self._peak_force * 0.995, self._force, 1.0)
        self.update()

    def set_confidence_threshold(self, threshold):
        self._confidence_threshold = max(0.0, min(1.0, float(threshold)))
        self.update()

    def set_length_scale(self, scale):
        self._length_scale = max(0.1, float(scale))
        self.update()

    def _pressure_color(self, value, peak_value):
        ratio = 0.0 if peak_value <= 0.0 else max(0.0, min(1.0, value / peak_value))
        red = int(18 + 80 * ratio)
        green = int(26 + 180 * ratio)
        blue = int(34 + 160 * ratio)
        return QtGui.QColor(red, green, blue)

    def paintEvent(self, _event):
        painter = QtGui.QPainter(self)
        try:
            antialiasing = getattr(QtGui.QPainter, "Antialiasing", QtGui.QPainter.RenderHint.Antialiasing)
            painter.setRenderHint(antialiasing, True)

            rect = self.rect().adjusted(1, 1, -1, -1)
            painter.fillRect(rect, QtGui.QColor("#0b0f15"))

            border_pen = QtGui.QPen(QtGui.QColor("#27313f"), 1)
            painter.setPen(border_pen)
            painter.drawRoundedRect(rect, 7, 7)

            title_font = painter.font()
            title_font.setBold(True)
            title_font.setPointSize(13)
            painter.setFont(title_font)
            painter.setPen(QtGui.QPen(QtGui.QColor("#f2f6fb"), 1))
            painter.drawText(rect.left() + 22, rect.top() + 30, self._title)

            value_font = painter.font()
            value_font.setBold(False)
            value_font.setPointSize(10)
            painter.setFont(value_font)
            painter.setPen(QtGui.QPen(QtGui.QColor("#8fa3ba"), 1))
            painter.drawText(rect.left() + 22, rect.top() + 52, "layout: p00 p10 / p01 p11")

            map_size = min(rect.width() - 52.0, rect.height() * 0.42)
            map_rect = QtCore.QRectF(rect.left() + 22, rect.top() + 74, map_size, map_size)
            if map_rect.width() < rect.width() - 44:
                map_rect.moveLeft(rect.center().x() - (map_rect.width() / 2.0))

            cell_w = map_rect.width() / 2.0
            cell_h = map_rect.height() / 2.0
            center = map_rect.center()
            peak_pressure = max(max(self._pressures), 1.0)
            cells = [
                ("P00", self._pressures[0], QtCore.QRectF(map_rect.left(), map_rect.top(), cell_w, cell_h)),
                ("P10", self._pressures[1], QtCore.QRectF(map_rect.left() + cell_w, map_rect.top(), cell_w, cell_h)),
                ("P01", self._pressures[2], QtCore.QRectF(map_rect.left(), map_rect.top() + cell_h, cell_w, cell_h)),
                ("P11", self._pressures[3], QtCore.QRectF(map_rect.left() + cell_w, map_rect.top() + cell_h, cell_w, cell_h)),
            ]

            for label, value, cell_rect in cells:
                painter.setPen(QtGui.QPen(QtGui.QColor("#314055"), 1))
                painter.setBrush(QtGui.QBrush(self._pressure_color(value, peak_pressure)))
                painter.drawRoundedRect(cell_rect.adjusted(4, 4, -4, -4), 12, 12)
                painter.setPen(QtGui.QPen(QtGui.QColor("#f2f6fb"), 1))
                painter.drawText(int(cell_rect.left() + 16), int(cell_rect.top() + 24), label)
                painter.setPen(QtGui.QPen(QtGui.QColor("#d9e2ef"), 1))
                painter.drawText(int(cell_rect.left() + 16), int(cell_rect.top() + 50), f"{value:7.1f}")

            painter.setPen(QtGui.QPen(QtGui.QColor("#27313f"), 1))
            painter.setBrush(QtGui.QBrush())
            painter.drawRoundedRect(map_rect, 14, 14)
            painter.drawLine(QtCore.QPointF(center.x(), map_rect.top()), QtCore.QPointF(center.x(), map_rect.bottom()))
            painter.drawLine(QtCore.QPointF(map_rect.left(), center.y()), QtCore.QPointF(map_rect.right(), center.y()))

            normalized = 0.0 if self._peak_force <= 0 else min(1.0, self._force / self._peak_force)
            show_arrow = self._force > 0.001 and self._confidence >= self._confidence_threshold
            cop_point = QtCore.QPointF(
                center.x() + self._cop_x * (map_rect.width() * 0.25),
                center.y() - self._cop_y * (map_rect.height() * 0.25),
            )

            if self._normal_force > 0.001:
                painter.setPen(QtGui.QPen(QtGui.QColor("#f7f9fc"), 2))
                painter.setBrush(QtGui.QBrush(QtGui.QColor("#ff6b8a")))
                painter.drawEllipse(cop_point, 6.0, 6.0)

            if show_arrow:
                length = map_rect.width() * (0.12 + 0.34 * normalized) * self._length_scale
                length = min(length, map_rect.width() * 0.46)
                end = QtCore.QPointF(
                    cop_point.x() + math.cos(self._theta) * length,
                    cop_point.y() - math.sin(self._theta) * length,
                )

                color = QtGui.QColor("#57d5ff")
                if self._confidence >= 0.45:
                    color = QtGui.QColor("#76e36f")
                if self._confidence < 0.15:
                    color = QtGui.QColor("#ffc857")

                solid_line = getattr(QtCore.Qt, "SolidLine", QtCore.Qt.PenStyle.SolidLine)
                round_cap = getattr(QtCore.Qt, "RoundCap", QtCore.Qt.PenCapStyle.RoundCap)
                round_join = getattr(QtCore.Qt, "RoundJoin", QtCore.Qt.PenJoinStyle.RoundJoin)
                painter.setPen(QtGui.QPen(color, 5, solid_line, round_cap, round_join))
                painter.drawLine(cop_point, end)

                head_angle = 0.55
                head_len = 14.0 + 8.0 * normalized
                for sign in (-1.0, 1.0):
                    angle = self._theta + math.pi + sign * head_angle
                    head = QtCore.QPointF(
                        end.x() + math.cos(angle) * head_len,
                        end.y() - math.sin(angle) * head_len,
                    )
                    painter.drawLine(end, head)

            painter.setPen(QtGui.QPen(QtGui.QColor("#d9e2ef"), 1))
            value_font.setPointSize(11)
            painter.setFont(value_font)
            text_left = int(rect.left() + 24)
            right_text_left = int(rect.center().x() + 10)
            text_top = int(map_rect.bottom() + 42)
            degrees = math.degrees(self._theta)
            painter.drawText(text_left, text_top, f"Fz total: {self._normal_force:8.1f}")
            painter.drawText(text_left, text_top + 28, f"Fx proxy: {self._force_x:8.3f}")
            painter.drawText(text_left, text_top + 56, f"Fy proxy: {self._force_y:8.3f}")
            painter.drawText(text_left, text_top + 84, f"Ft mag : {self._force:8.3f}")
            painter.drawText(right_text_left, text_top, f"theta : {degrees:7.1f} deg")
            painter.drawText(right_text_left, text_top + 28, f"conf  : {self._confidence:7.3f}")
            painter.drawText(right_text_left, text_top + 56, f"CoP x : {self._cop_x:7.3f}")
            painter.drawText(right_text_left, text_top + 84, f"CoP y : {self._cop_y:7.3f}")
            painter.drawText(text_left, text_top + 118, f"dx: {self._diff_x:8.1f}   dy: {self._diff_y:8.1f}")
            painter.drawText(text_left, text_top + 146, f"threshold: {self._confidence_threshold:4.2f}   scale: {self._length_scale:3.1f}x")
            if not show_arrow and self._force > 0.001:
                painter.setPen(QtGui.QPen(QtGui.QColor("#ffc857"), 1))
                painter.drawText(text_left, text_top + 174, "arrow hidden: confidence below threshold")
        finally:
            painter.end()


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.resize(1280, 760)

        self.data_buffer = AlgoDataBuffer()
        self.data_recorder = SerialDataRecorder()
        self.scanner = SerialPortScanner()
        self.reader = None
        self.current_port = None
        self.dfu_worker = None
        self._upgrade_in_progress = False
        self._upgrade_reconnect_port = None
        self._upgrade_reconnect_attempts = 0
        self._startup_auto_connect_done = False
        self._display_config_path = display_config_path()
        self._display_config_loading = False
        self._display_config_save_timer = QtCore.QTimer(self)
        self._display_config_save_timer.setSingleShot(True)
        self._display_config_save_timer.setInterval(400)
        self._display_config_save_timer.timeout.connect(self._save_display_config)
        self.status_text = "Scanning " + TARGET_PORT_NAME
        self.rx_fps = 0.0
        self.total_frames = 0
        self.sample_count = DEFAULT_HISTORY_LENGTH
        self.channel_count = CHANNEL_COUNT
        self.raw_y_min = 0
        self.raw_y_max = 8000
        self.k_y_min = -300.0
        self.k_y_max = 300.0
        self.channel_colors = ["#57d5ff", "#ff6b8a", "#76e36f", "#ffc857",
                               "#b78cff", "#4dd6b7", "#ff9f43", "#d8e3ff"]
        self._plot_x_values = list(range(self.sample_count))
        self._last_snapshot_version = -1
        self._window_title_text = ""
        self._rx_fps_display_text = ""
        self._raw_state_regions = []
        self._raw_state_region_states = []
        self._raw_state_labels = []
        self._raw_state_history_cache = None

        self.raw_curves = []
        self.baseline_curves = []
        self.signal_curves = []
        self.fast_k_curves = []
        self.slow_k_curves = []
        self.channel_4567_signal_sum_curve = None
        self.raw_checkboxes = []
        self.baseline_checkboxes = []
        self.signal_checkboxes = []
        self.fast_k_checkboxes = []
        self.slow_k_checkboxes = []
        self.channel_4567_signal_sum_checkbox = None
        self.channel_4567_signal_sum_value_label = None
        self.raw_value_labels = []
        self.baseline_value_labels = []
        self.signal_value_labels = []
        self.fast_k_value_labels = []
        self.slow_k_value_labels = []
        self.noise_value_labels = []
        self.state_value_labels = []
        self.port_combo = None
        self.scan_button = None
        self.connect_button = None
        self.recal_button = None
        self.record_button = None
        self.rx_fps_value_label = None
        self.firmware_path_edit = None
        self.firmware_browse_button = None
        self.upgrade_button = None
        self.upgrade_progress = None
        self.force_vector_panel = None
        self.finger_pad_force_vector_panel = None
        self.run_force_panel = None
        self.run_force_widget = None
        self.run_finger_pad_force_widget = None
        self.force_vector_scroll = None
        self.force_vector_checkbox = None
        self.force_confidence_threshold_input = None
        self.force_length_scale_slider = None
        self.force_length_scale_input = None
        self.state_background_channel_combo = None
        self.raw_legend = None
        self.k_plot = None
        self.motor_control_widget = None
        self.control_tabs = None
        self.display_config_status_label = None
        self.display_config_save_button = None
        self.display_config_reload_button = None
        self.nsub_tier_combo = None
        self.nsub_apply_button = None
        self.nsub_status_label = None
        self._nsub_status_poll_attempts = 0
        self.tx_clk_div_input = None
        self.ref_cdac_input = None
        self.live_noise_labels = []

        self._build_ui()
        self._apply_style()
        self._update_channel_table_fixed_height()
        self._load_display_config_file(create_if_missing=True)
        self._connect_display_config_signals()
        self.update_window_title()

        self.refresh_timer = QtCore.QTimer(self)
        precise_timer = getattr(QtCore.Qt, "PreciseTimer", None)
        if precise_timer is None and hasattr(QtCore.Qt, "TimerType"):
            precise_timer = QtCore.Qt.TimerType.PreciseTimer
        if precise_timer is not None and hasattr(self.refresh_timer, "setTimerType"):
            self.refresh_timer.setTimerType(precise_timer)
        self.refresh_timer.setInterval(max(1, int(round(1000.0 / float(GUI_REFRESH_HZ)))))
        self.refresh_timer.timeout.connect(self.refresh_plots)
        self.refresh_timer.start()

        QtCore.QTimer.singleShot(100, self._auto_connect_on_startup)

    def closeEvent(self, event):
        if self._upgrade_in_progress or (
            self.dfu_worker is not None and self.dfu_worker.isRunning()
        ):
            QtWidgets.QMessageBox.warning(
                self,
                "Firmware upgrade in progress",
                "固件正在升级，当前不能关闭窗口。",
            )
            event.ignore()
            return

        self._upgrade_reconnect_port = None
        self._display_config_save_timer.stop()
        self._save_display_config()
        self.refresh_timer.stop()
        self.disconnect_serial()
        if self.motor_control_widget is not None:
            self.motor_control_widget.shutdown()
        super().closeEvent(event)

    def _build_ui(self):
        central = QtWidgets.QWidget()
        root = QtWidgets.QHBoxLayout(central)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(10)
        self.setCentralWidget(central)

        self.run_force_panel = QtWidgets.QWidget()
        run_force_layout = QtWidgets.QVBoxLayout(self.run_force_panel)
        run_force_layout.setContentsMargins(0, 0, 0, 0)
        run_force_layout.setSpacing(10)
        self.run_force_widget = RunForceWidget("Fingertip Force")
        self.run_finger_pad_force_widget = RunForceWidget("Finger Pad Force")
        run_force_layout.addWidget(self.run_force_widget)
        run_force_layout.addWidget(self.run_finger_pad_force_widget)
        run_force_layout.addStretch(1)
        self.run_force_panel.setVisible(False)

        self.force_vector_panel = ForceVectorWidget("Fingertip 3D Force")
        self.finger_pad_force_vector_panel = ForceVectorWidget("Finger Pad 3D Force")
        force_vector_container = QtWidgets.QWidget()
        force_vector_layout = QtWidgets.QVBoxLayout(force_vector_container)
        force_vector_layout.setContentsMargins(0, 0, 0, 0)
        force_vector_layout.setSpacing(10)
        force_vector_layout.addWidget(self.force_vector_panel)
        force_vector_layout.addWidget(self.finger_pad_force_vector_panel)
        force_vector_layout.addStretch(1)
        self.force_vector_scroll = QtWidgets.QScrollArea()
        self.force_vector_scroll.setWidgetResizable(True)
        no_frame = getattr(QtWidgets.QFrame, "NoFrame", QtWidgets.QFrame.Shape.NoFrame)
        self.force_vector_scroll.setFrameShape(no_frame)
        self.force_vector_scroll.setWidget(force_vector_container)
        self.force_vector_scroll.setVisible(False)

        plot_panel = QtWidgets.QWidget()
        plot_layout = QtWidgets.QVBoxLayout(plot_panel)
        plot_layout.setContentsMargins(0, 0, 0, 0)
        plot_layout.setSpacing(10)

        self.raw_plot = pg.PlotWidget(viewBox=NoWheelViewBox())
        self.raw_plot.setBackground("#05070a")
        self.raw_plot.showGrid(x=True, y=True, alpha=0.18)
        self.raw_plot.setLabel("left", "Raw / Baseline")
        self.raw_plot.setLabel("bottom", "Frame")
        self.raw_plot.setXRange(0, self.sample_count - 1)
        self.raw_plot.setYRange(0, 8000)
        self.raw_legend = self.raw_plot.addLegend(offset=(12, 12))
        plot_layout.addWidget(self.raw_plot, 1)

        self.k_plot = pg.PlotWidget(viewBox=NoWheelViewBox())
        self.k_plot.setBackground("#05070a")
        self.k_plot.showGrid(x=True, y=True, alpha=0.18)
        self.k_plot.setLabel("left", "Fast / Slow K", units="%/s")
        self.k_plot.setLabel("bottom", "Frame")
        self.k_plot.setXRange(0, self.sample_count - 1)
        self.k_plot.addLegend(offset=(12, 12))
        self.k_plot.setYRange(self.k_y_min, self.k_y_max)
        self.k_plot.setXLink(self.raw_plot)
        plot_layout.addWidget(self.k_plot, 1)

        self.signal_plot = pg.PlotWidget(viewBox=NoWheelViewBox())
        self.signal_plot.setBackground("#05070a")
        self.signal_plot.showGrid(x=True, y=True, alpha=0.18)
        self.signal_plot.setLabel("left", "Signal")
        self.signal_plot.setLabel("bottom", "Frame")
        self.signal_plot.setXRange(0, self.sample_count - 1)
        self.signal_plot.setYRange(0, 1000)
        self.signal_plot.addLegend(offset=(12, 12))
        self.signal_plot.setXLink(self.raw_plot)
        plot_layout.addWidget(self.signal_plot, 1)

        self._create_curves()

        control_panel = QtWidgets.QFrame()
        control_panel.setObjectName("ControlPanel")
        controls = QtWidgets.QVBoxLayout(control_panel)
        controls.setContentsMargins(10, 10, 10, 10)
        controls.setSpacing(8)

        self.control_tabs = QtWidgets.QTabWidget()
        self.control_tabs.setObjectName("ControlTabs")

        monitor_tab = QtWidgets.QWidget()
        monitor_controls = QtWidgets.QVBoxLayout(monitor_tab)
        monitor_controls.setContentsMargins(8, 8, 8, 8)
        monitor_controls.setSpacing(8)

        plot_settings_tab = QtWidgets.QWidget()
        plot_settings_controls = QtWidgets.QVBoxLayout(plot_settings_tab)
        plot_settings_controls.setContentsMargins(8, 8, 8, 8)
        plot_settings_controls.setSpacing(8)

        connection_tab = QtWidgets.QWidget()
        connection_controls = QtWidgets.QVBoxLayout(connection_tab)
        connection_controls.setContentsMargins(8, 8, 8, 8)
        connection_controls.setSpacing(8)

        self.control_tabs.addTab(monitor_tab, "监控")
        self.control_tabs.addTab(plot_settings_tab, "波形设置")
        self.control_tabs.addTab(connection_tab, "连接 / 升级")
        self.control_tabs.setCurrentIndex(0)
        controls.addWidget(self.control_tabs, 1)

        self.status_label = QtWidgets.QLabel(self.status_text)
        self.status_label.setObjectName("StatusLabel")
        self.status_label.setWordWrap(True)

        self.record_button = QtWidgets.QPushButton("Start Save")
        self.record_button.clicked.connect(self.toggle_recording)
        self.record_button.setEnabled(False)

        rx_fps_panel = QtWidgets.QFrame()
        rx_fps_panel.setObjectName("RxFpsPanel")
        rx_fps_layout = QtWidgets.QVBoxLayout(rx_fps_panel)
        rx_fps_layout.setContentsMargins(12, 8, 12, 8)
        rx_fps_layout.setSpacing(0)

        rx_fps_title = QtWidgets.QLabel("RX DATA FPS")
        rx_fps_title.setObjectName("RxFpsTitle")
        rx_fps_layout.addWidget(rx_fps_title)

        self.rx_fps_value_label = QtWidgets.QLabel("0.0 FPS")
        self.rx_fps_value_label.setObjectName("RxFpsValue")
        self.rx_fps_value_label.setAlignment(
            getattr(QtCore.Qt, "AlignCenter", QtCore.Qt.AlignmentFlag.AlignCenter)
        )
        rx_fps_layout.addWidget(self.rx_fps_value_label)

        rx_fps_note = QtWidgets.QLabel("Serial sensor frames / second · 1 s rolling")
        rx_fps_note.setObjectName("RxFpsNote")
        rx_fps_layout.addWidget(rx_fps_note)
        monitor_controls.addWidget(rx_fps_panel)
        monitor_controls.addWidget(self.status_label)
        monitor_controls.addWidget(self.record_button)

        matrix_config_group = QtWidgets.QGroupBox("CH4-CH7 动态参数（仅 RAM）")
        matrix_config_layout = QtWidgets.QGridLayout(matrix_config_group)
        matrix_config_layout.setHorizontalSpacing(8)
        matrix_config_layout.setVerticalSpacing(6)

        self.nsub_tier_combo = QtWidgets.QSpinBox()
        self.nsub_tier_combo.setRange(1, 16383)
        self.nsub_tier_combo.setSingleStep(100)
        self.nsub_tier_combo.setValue(400)
        matrix_config_layout.addWidget(QtWidgets.QLabel("Nsub"), 0, 0)
        matrix_config_layout.addWidget(self.nsub_tier_combo, 0, 1)

        self.tx_clk_div_input = QtWidgets.QSpinBox()
        self.tx_clk_div_input.setRange(4, 4096)
        self.tx_clk_div_input.setSingleStep(2)
        self.tx_clk_div_input.setValue(46)
        self.tx_clk_div_input.setToolTip("CSX Tx divider 必须是 4～4096 范围内的偶数")
        matrix_config_layout.addWidget(QtWidgets.QLabel("Tx Clock Divider"), 0, 2)
        matrix_config_layout.addWidget(self.tx_clk_div_input, 0, 3)

        self.ref_cdac_input = QtWidgets.QSpinBox()
        self.ref_cdac_input.setRange(1, 255)
        self.ref_cdac_input.setValue(48)
        matrix_config_layout.addWidget(QtWidgets.QLabel("Reference CDAC"), 0, 4)
        matrix_config_layout.addWidget(self.ref_cdac_input, 0, 5)

        self.nsub_apply_button = QtWidgets.QPushButton("应用到 CH4-CH7")
        self.nsub_apply_button.setEnabled(False)
        self.nsub_apply_button.clicked.connect(self.apply_nsub_tier)
        matrix_config_layout.addWidget(self.nsub_apply_button, 0, 6)

        self.nsub_status_label = QtWidgets.QLabel("等待设备返回当前配置")
        self.nsub_status_label.setWordWrap(True)
        matrix_config_layout.addWidget(self.nsub_status_label, 1, 0, 1, 7)
        monitor_controls.addWidget(matrix_config_group)

        history_row = QtWidgets.QHBoxLayout()
        history_row.addWidget(QtWidgets.QLabel("History"))
        self.history_input = QtWidgets.QSpinBox()
        self.history_input.setRange(MIN_HISTORY_LENGTH, MAX_HISTORY_LENGTH)
        self.history_input.setSingleStep(50)
        self.history_input.setValue(DEFAULT_HISTORY_LENGTH)
        self.history_input.valueChanged.connect(self.on_history_length_changed)
        history_row.addWidget(self.history_input, 1)
        plot_settings_controls.addLayout(history_row)

        raw_axis_row = QtWidgets.QHBoxLayout()
        self.raw_auto_checkbox = QtWidgets.QCheckBox("Raw Auto")
        self.raw_auto_checkbox.setChecked(False)
        self.raw_auto_checkbox.stateChanged.connect(self.on_raw_y_axis_changed)
        self.raw_y_min_input = QtWidgets.QSpinBox()
        self.raw_y_min_input.setRange(0, 65535)
        self.raw_y_min_input.setValue(self.raw_y_min)
        self.raw_y_max_input = QtWidgets.QSpinBox()
        self.raw_y_max_input.setRange(0, 65535)
        self.raw_y_max_input.setValue(self.raw_y_max)
        self.raw_y_apply_button = QtWidgets.QPushButton("Apply")
        self.raw_y_apply_button.clicked.connect(self.on_raw_y_range_apply)
        raw_axis_row.addWidget(self.raw_auto_checkbox)
        raw_axis_row.addWidget(self.raw_y_min_input, 1)
        raw_axis_row.addWidget(self.raw_y_max_input, 1)
        raw_axis_row.addWidget(self.raw_y_apply_button)
        plot_settings_controls.addLayout(raw_axis_row)

        k_axis_row = QtWidgets.QHBoxLayout()
        self.k_auto_checkbox = QtWidgets.QCheckBox("K Auto")
        self.k_auto_checkbox.setChecked(False)
        self.k_auto_checkbox.stateChanged.connect(self.on_k_y_axis_changed)
        self.k_y_min_input = QtWidgets.QDoubleSpinBox()
        self.k_y_min_input.setRange(-100000.0, 100000.0)
        self.k_y_min_input.setDecimals(2)
        self.k_y_min_input.setSingleStep(1.0)
        self.k_y_min_input.setValue(self.k_y_min)
        self.k_y_max_input = QtWidgets.QDoubleSpinBox()
        self.k_y_max_input.setRange(-100000.0, 100000.0)
        self.k_y_max_input.setDecimals(2)
        self.k_y_max_input.setSingleStep(1.0)
        self.k_y_max_input.setValue(self.k_y_max)
        self.k_y_apply_button = QtWidgets.QPushButton("Apply")
        self.k_y_apply_button.clicked.connect(self.on_k_y_range_apply)
        k_axis_row.addWidget(self.k_auto_checkbox)
        k_axis_row.addWidget(self.k_y_min_input, 1)
        k_axis_row.addWidget(self.k_y_max_input, 1)
        k_axis_row.addWidget(self.k_y_apply_button)
        plot_settings_controls.addLayout(k_axis_row)

        state_background_row = QtWidgets.QHBoxLayout()
        state_background_row.addWidget(QtWidgets.QLabel("Raw BG State CH"))
        self.state_background_channel_combo = QtWidgets.QComboBox()
        for index in range(CHANNEL_COUNT):
            self.state_background_channel_combo.addItem(f"CH{index}", index)
        self.state_background_channel_combo.setCurrentIndex(CHANNEL_COUNT - 1)
        self.state_background_channel_combo.currentIndexChanged.connect(
            self.on_state_background_channel_changed
        )
        state_background_row.addWidget(self.state_background_channel_combo, 1)
        plot_settings_controls.addLayout(state_background_row)

        signal_axis_row = QtWidgets.QHBoxLayout()
        self.signal_auto_checkbox = QtWidgets.QCheckBox("Signal Auto")
        self.signal_auto_checkbox.setChecked(False)
        self.signal_auto_checkbox.stateChanged.connect(self.on_signal_y_axis_changed)
        self.signal_y_max_input = QtWidgets.QSpinBox()
        self.signal_y_max_input.setRange(1, 65535)
        self.signal_y_max_input.setValue(1000)
        self.signal_y_max_input.valueChanged.connect(self.on_signal_y_axis_changed)
        signal_axis_row.addWidget(self.signal_auto_checkbox)
        signal_axis_row.addWidget(self.signal_y_max_input, 1)
        plot_settings_controls.addLayout(signal_axis_row)

        self.force_vector_checkbox = QtWidgets.QCheckBox("Show 3D Force Detail")
        self.force_vector_checkbox.setChecked(False)
        self.force_vector_checkbox.stateChanged.connect(self.on_force_vector_visibility_changed)
        plot_settings_controls.addWidget(self.force_vector_checkbox)

        force_threshold_row = QtWidgets.QHBoxLayout()
        force_threshold_row.addWidget(QtWidgets.QLabel("Force Conf Min"))
        self.force_confidence_threshold_input = QtWidgets.QDoubleSpinBox()
        self.force_confidence_threshold_input.setRange(0.0, 1.0)
        self.force_confidence_threshold_input.setDecimals(2)
        self.force_confidence_threshold_input.setSingleStep(0.05)
        self.force_confidence_threshold_input.setValue(0.10)
        self.force_confidence_threshold_input.valueChanged.connect(self.on_force_confidence_threshold_changed)
        force_threshold_row.addWidget(self.force_confidence_threshold_input, 1)
        plot_settings_controls.addLayout(force_threshold_row)

        force_scale_row = QtWidgets.QHBoxLayout()
        force_scale_row.addWidget(QtWidgets.QLabel("Arrow Scale"))
        horizontal = QtCore.Qt.Horizontal if hasattr(QtCore.Qt, "Horizontal") else QtCore.Qt.Orientation.Horizontal
        self.force_length_scale_slider = QtWidgets.QSlider(horizontal)
        self.force_length_scale_slider.setRange(10, 400)
        self.force_length_scale_slider.setSingleStep(10)
        self.force_length_scale_slider.setPageStep(25)
        self.force_length_scale_slider.setValue(200)
        self.force_length_scale_slider.valueChanged.connect(self.on_force_length_scale_slider_changed)
        force_scale_row.addWidget(self.force_length_scale_slider, 1)
        self.force_length_scale_input = QtWidgets.QDoubleSpinBox()
        self.force_length_scale_input.setRange(0.1, 4.0)
        self.force_length_scale_input.setDecimals(1)
        self.force_length_scale_input.setSingleStep(0.1)
        self.force_length_scale_input.setSuffix("x")
        self.force_length_scale_input.setValue(2.0)
        self.force_length_scale_input.valueChanged.connect(self.on_force_length_scale_input_changed)
        force_scale_row.addWidget(self.force_length_scale_input)
        plot_settings_controls.addLayout(force_scale_row)

        display_config_row = QtWidgets.QHBoxLayout()
        self.display_config_status_label = QtWidgets.QLabel("显示配置: display_config.json")
        self.display_config_status_label.setObjectName("DisplayConfigStatus")
        self.display_config_status_label.setToolTip(str(self._display_config_path))
        display_config_row.addWidget(self.display_config_status_label, 1)
        self.display_config_reload_button = QtWidgets.QPushButton("重新读取")
        self.display_config_reload_button.clicked.connect(self._load_display_config)
        display_config_row.addWidget(self.display_config_reload_button)
        self.display_config_save_button = QtWidgets.QPushButton("保存配置")
        self.display_config_save_button.clicked.connect(self._save_display_config)
        display_config_row.addWidget(self.display_config_save_button)
        plot_settings_controls.addLayout(display_config_row)
        plot_settings_controls.addStretch(1)

        self.table = QtWidgets.QTableWidget(CHANNEL_COUNT + 1, 14)
        self.table.setObjectName("ChannelTable")
        self.table.setHorizontalHeaderLabels([
            "State", "CH", "实时Noise σ64", "Raw", "Base", "Sig", "Fast K", "Slow K",
            "Raw Val", "Base Val", "Sig Val", "Fast K [%/s]", "Slow K [%/s]", "原 Noise"
        ])
        self.table.verticalHeader().setVisible(False)
        no_selection = getattr(
            QtWidgets.QAbstractItemView,
            "NoSelection",
            QtWidgets.QAbstractItemView.SelectionMode.NoSelection,
        )
        no_edit_triggers = getattr(
            QtWidgets.QAbstractItemView,
            "NoEditTriggers",
            QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers,
        )
        resize_to_contents = getattr(
            QtWidgets.QHeaderView,
            "ResizeToContents",
            QtWidgets.QHeaderView.ResizeMode.ResizeToContents,
        )
        interactive_resize = getattr(
            QtWidgets.QHeaderView,
            "Interactive",
            QtWidgets.QHeaderView.ResizeMode.Interactive,
        )
        self.table.setSelectionMode(no_selection)
        self.table.setEditTriggers(no_edit_triggers)
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.horizontalHeader().setSectionResizeMode(resize_to_contents)

        # 为完整显示 FLOATING 等较长状态名称，单独加宽状态列。
        self.table.horizontalHeader().setSectionResizeMode(0, interactive_resize)
        self.table.setColumnWidth(0, 92)
        monitor_controls.addWidget(self.table)
        self._populate_table()
        self._create_channel_4567_signal_sum_row()

        self.motor_control_widget = MotorControlWidget(
            parent=self,
            sensor_sample_provider=self.data_buffer.latest_sensor_sample,
        )
        monitor_controls.addWidget(self.motor_control_widget, 1)

        port_row = QtWidgets.QHBoxLayout()
        port_row.addWidget(QtWidgets.QLabel("Port"))
        self.port_combo = QtWidgets.QComboBox()
        self.port_combo.setMinimumContentsLength(18)
        self.port_combo.currentIndexChanged.connect(self.on_port_selection_changed)
        port_row.addWidget(self.port_combo, 1)
        connection_controls.addLayout(port_row)

        mode_row = QtWidgets.QHBoxLayout()
        mode_row.addWidget(QtWidgets.QLabel("Output"))
        self.output_mode_combo = QtWidgets.QComboBox()
        self.output_mode_combo.addItem("Run", OUTPUT_MODE_RUN)
        self.output_mode_combo.addItem("Debug", OUTPUT_MODE_DEBUG)
        self.output_mode_combo.currentIndexChanged.connect(self.on_output_mode_changed)
        self.output_mode_combo.setCurrentIndex(1)
        mode_row.addWidget(self.output_mode_combo, 1)
        connection_controls.addLayout(mode_row)

        firmware_row = QtWidgets.QHBoxLayout()
        firmware_row.addWidget(QtWidgets.QLabel("Firmware"))
        self.firmware_path_edit = QtWidgets.QLineEdit(str(DEFAULT_FIRMWARE_PATH))
        self.firmware_path_edit.setToolTip(
            "可选择 hex 或 cyacd2；选择 hex 时会自动使用同目录的 _crc.cyacd2"
        )
        firmware_row.addWidget(self.firmware_path_edit, 1)
        self.firmware_browse_button = QtWidgets.QPushButton("Browse")
        self.firmware_browse_button.clicked.connect(self.browse_firmware)
        firmware_row.addWidget(self.firmware_browse_button)
        connection_controls.addLayout(firmware_row)

        upgrade_row = QtWidgets.QHBoxLayout()
        self.upgrade_progress = QtWidgets.QProgressBar()
        self.upgrade_progress.setRange(0, 100)
        self.upgrade_progress.setValue(0)
        self.upgrade_progress.setFormat("DFU %p%")
        upgrade_row.addWidget(self.upgrade_progress, 1)
        self.upgrade_button = QtWidgets.QPushButton("Upgrade")
        self.upgrade_button.clicked.connect(self.start_firmware_upgrade)
        upgrade_row.addWidget(self.upgrade_button)
        connection_controls.addLayout(upgrade_row)

        button_row = QtWidgets.QHBoxLayout()
        self.connect_button = QtWidgets.QPushButton("Connect")
        self.connect_button.clicked.connect(self.toggle_connection)
        self.scan_button = QtWidgets.QPushButton("Scan")
        self.scan_button.clicked.connect(self.refresh_ports)
        self.recal_button = QtWidgets.QPushButton("Recal")
        self.recal_button.clicked.connect(self.send_recalibration_command)
        self.recal_button.setEnabled(False)
        button_row.addWidget(self.connect_button)
        button_row.addWidget(self.scan_button)
        button_row.addWidget(self.recal_button)
        connection_controls.addLayout(button_row)
        connection_controls.addStretch(1)

        root.addWidget(self.run_force_panel, 3)
        root.addWidget(self.force_vector_scroll, 3)
        root.addWidget(plot_panel, 8)
        root.addWidget(control_panel, 5)
        self.on_channel_visibility_changed(0)

    def _create_curves(self):
        for index in range(CHANNEL_COUNT):
            self._create_channel_curves(index)

        self.channel_4567_signal_sum_curve = self.signal_plot.plot(
            [0] * self.sample_count,
            pen=pg.mkPen(color="#ffffff", width=3),
            name="S4+S5+S6+S7",
        )

    def _update_channel_table_fixed_height(self):
        header_height = self.table.horizontalHeader().sizeHint().height()
        row_height = sum(
            self.table.rowHeight(row)
            for row in range(self.table.rowCount())
            if not self.table.isRowHidden(row)
        )
        scroll_height = self.table.horizontalScrollBar().sizeHint().height()
        border_height = (self.table.frameWidth() * 2) + 4
        table_height = header_height + row_height + scroll_height + border_height
        self.table.setFixedHeight(table_height)

    def _connect_display_config_signals(self):
        value_widgets = (
            self.history_input,
            self.raw_y_min_input,
            self.raw_y_max_input,
            self.k_y_min_input,
            self.k_y_max_input,
            self.signal_y_max_input,
            self.force_confidence_threshold_input,
            self.force_length_scale_input,
        )
        for widget in value_widgets:
            widget.valueChanged.connect(self._schedule_display_config_save)

        check_widgets = (
            self.raw_auto_checkbox,
            self.k_auto_checkbox,
            self.signal_auto_checkbox,
            self.force_vector_checkbox,
        )
        for widget in check_widgets:
            widget.stateChanged.connect(self._schedule_display_config_save)

        self.state_background_channel_combo.currentIndexChanged.connect(
            self._schedule_display_config_save
        )

        channel_checkbox_groups = (
            self.raw_checkboxes,
            self.baseline_checkboxes,
            self.signal_checkboxes,
            self.fast_k_checkboxes,
            self.slow_k_checkboxes,
        )
        for checkbox_group in channel_checkbox_groups:
            for checkbox_widget in checkbox_group:
                checkbox_widget.checkbox.stateChanged.connect(
                    self._schedule_display_config_save
                )

        if self.channel_4567_signal_sum_checkbox is not None:
            self.channel_4567_signal_sum_checkbox.checkbox.stateChanged.connect(
                self._schedule_display_config_save
            )

    def _schedule_display_config_save(self, *_args):
        if not self._display_config_loading:
            self._display_config_save_timer.start()

    def _display_config_snapshot(self):
        channels = []
        for index in range(len(self.raw_checkboxes)):
            channels.append({
                "raw": self.raw_checkboxes[index].checkbox.isChecked(),
                "baseline": self.baseline_checkboxes[index].checkbox.isChecked(),
                "signal": self.signal_checkboxes[index].checkbox.isChecked(),
                "fast_k": self.fast_k_checkboxes[index].checkbox.isChecked(),
                "slow_k": self.slow_k_checkboxes[index].checkbox.isChecked(),
            })

        return {
            "version": 1,
            "history_length": self.history_input.value(),
            "raw_axis": {
                "auto": self.raw_auto_checkbox.isChecked(),
                "min": self.raw_y_min_input.value(),
                "max": self.raw_y_max_input.value(),
            },
            "k_axis": {
                "auto": self.k_auto_checkbox.isChecked(),
                "min": self.k_y_min_input.value(),
                "max": self.k_y_max_input.value(),
            },
            "signal_axis": {
                "auto": self.signal_auto_checkbox.isChecked(),
                "max": self.signal_y_max_input.value(),
            },
            "state_background_channel": self.state_background_channel_combo.currentData(),
            "force_detail_visible": self.force_vector_checkbox.isChecked(),
            "force_confidence_min": self.force_confidence_threshold_input.value(),
            "force_arrow_scale": self.force_length_scale_input.value(),
            "channels": channels,
            "channel_4567_signal_sum": (
                self.channel_4567_signal_sum_checkbox.checkbox.isChecked()
                if self.channel_4567_signal_sum_checkbox is not None
                else True
            ),
        }

    @Slot()
    def _save_display_config(self):
        if self._display_config_loading:
            return

        config = self._display_config_snapshot()
        temporary_path = self._display_config_path.with_suffix(".json.tmp")
        try:
            self._display_config_path.parent.mkdir(parents=True, exist_ok=True)
            temporary_path.write_text(
                json.dumps(config, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
            temporary_path.replace(self._display_config_path)
        except OSError as exc:
            self._set_display_config_status(f"显示配置保存失败: {exc}", error=True)
            return

        self._set_display_config_status("显示配置: 已保存")

    @Slot()
    def _load_display_config(self):
        self._load_display_config_file(create_if_missing=False)

    def _load_display_config_file(self, create_if_missing=False):
        self._display_config_save_timer.stop()
        try:
            config = json.loads(self._display_config_path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            if create_if_missing:
                self._save_display_config()
            else:
                self._set_display_config_status("显示配置文件不存在", error=True)
            return
        except (OSError, json.JSONDecodeError, TypeError) as exc:
            self._set_display_config_status(f"显示配置读取失败: {exc}", error=True)
            return

        if not isinstance(config, dict):
            self._set_display_config_status("显示配置读取失败: JSON 根节点必须是对象", error=True)
            return

        self._display_config_loading = True
        try:
            history_length = config.get("history_length")
            if isinstance(history_length, int) and not isinstance(history_length, bool):
                if MIN_HISTORY_LENGTH <= history_length <= MAX_HISTORY_LENGTH:
                    self.history_input.setValue(history_length)

            raw_axis = config.get("raw_axis")
            if isinstance(raw_axis, dict):
                raw_auto = raw_axis.get("auto")
                raw_min = raw_axis.get("min")
                raw_max = raw_axis.get("max")
                if isinstance(raw_auto, bool):
                    self.raw_auto_checkbox.setChecked(raw_auto)
                if (
                    isinstance(raw_min, int)
                    and not isinstance(raw_min, bool)
                    and isinstance(raw_max, int)
                    and not isinstance(raw_max, bool)
                    and 0 <= raw_min < raw_max <= 65535
                ):
                    self.raw_y_min_input.setValue(raw_min)
                    self.raw_y_max_input.setValue(raw_max)

            k_axis = config.get("k_axis")
            if isinstance(k_axis, dict):
                k_auto = k_axis.get("auto")
                k_min = k_axis.get("min")
                k_max = k_axis.get("max")
                if isinstance(k_auto, bool):
                    self.k_auto_checkbox.setChecked(k_auto)
                if (
                    isinstance(k_min, (int, float))
                    and not isinstance(k_min, bool)
                    and isinstance(k_max, (int, float))
                    and not isinstance(k_max, bool)
                    and math.isfinite(float(k_min))
                    and math.isfinite(float(k_max))
                    and -100000.0 <= float(k_min) < float(k_max) <= 100000.0
                ):
                    self.k_y_min_input.setValue(float(k_min))
                    self.k_y_max_input.setValue(float(k_max))

            signal_axis = config.get("signal_axis")
            if isinstance(signal_axis, dict):
                signal_auto = signal_axis.get("auto")
                signal_max = signal_axis.get("max")
                if isinstance(signal_auto, bool):
                    self.signal_auto_checkbox.setChecked(signal_auto)
                if (
                    isinstance(signal_max, int)
                    and not isinstance(signal_max, bool)
                    and 1 <= signal_max <= 65535
                ):
                    self.signal_y_max_input.setValue(signal_max)

            state_channel = config.get("state_background_channel")
            if isinstance(state_channel, int) and not isinstance(state_channel, bool):
                state_channel_index = self.state_background_channel_combo.findData(state_channel)
                if state_channel_index >= 0:
                    self.state_background_channel_combo.setCurrentIndex(state_channel_index)

            force_detail_visible = config.get("force_detail_visible")
            if isinstance(force_detail_visible, bool):
                self.force_vector_checkbox.setChecked(force_detail_visible)

            force_confidence_min = config.get("force_confidence_min")
            if (
                isinstance(force_confidence_min, (int, float))
                and not isinstance(force_confidence_min, bool)
                and math.isfinite(float(force_confidence_min))
                and 0.0 <= float(force_confidence_min) <= 1.0
            ):
                self.force_confidence_threshold_input.setValue(float(force_confidence_min))

            force_arrow_scale = config.get("force_arrow_scale")
            if (
                isinstance(force_arrow_scale, (int, float))
                and not isinstance(force_arrow_scale, bool)
                and math.isfinite(float(force_arrow_scale))
                and 0.1 <= float(force_arrow_scale) <= 4.0
            ):
                self.force_length_scale_input.setValue(float(force_arrow_scale))

            channels = config.get("channels")
            if isinstance(channels, list):
                checkbox_groups = {
                    "raw": self.raw_checkboxes,
                    "baseline": self.baseline_checkboxes,
                    "signal": self.signal_checkboxes,
                    "fast_k": self.fast_k_checkboxes,
                    "slow_k": self.slow_k_checkboxes,
                }
                for index, channel_config in enumerate(channels[:len(self.raw_checkboxes)]):
                    if not isinstance(channel_config, dict):
                        continue
                    for key, checkbox_group in checkbox_groups.items():
                        checked = channel_config.get(key)
                        if isinstance(checked, bool):
                            checkbox_group[index].checkbox.setChecked(checked)

            signal_sum_visible = config.get("channel_4567_signal_sum")
            if (
                isinstance(signal_sum_visible, bool)
                and self.channel_4567_signal_sum_checkbox is not None
            ):
                self.channel_4567_signal_sum_checkbox.checkbox.setChecked(signal_sum_visible)
        finally:
            self._display_config_loading = False

        self.on_raw_y_range_apply()
        self.on_k_y_range_apply()
        self.on_signal_y_axis_changed(0)
        self.on_state_background_channel_changed(0)
        self.on_force_confidence_threshold_changed(
            self.force_confidence_threshold_input.value()
        )
        self.on_force_length_scale_input_changed(self.force_length_scale_input.value())
        self.on_channel_visibility_changed(0)
        self._set_display_config_status("显示配置: 已读取")

    def _set_display_config_status(self, text, error=False):
        if self.display_config_status_label is None:
            return
        self.display_config_status_label.setText(text)
        self.display_config_status_label.setToolTip(str(self._display_config_path))
        color = "#ff6b8a" if error else "#76e36f"
        self.display_config_status_label.setStyleSheet(f"color: {color};")

    def _create_channel_curves(self, index):
        color = self.channel_colors[index % len(self.channel_colors)]
        dash_line = getattr(QtCore.Qt, "DashLine", QtCore.Qt.PenStyle.DashLine)
        dot_line = getattr(QtCore.Qt, "DotLine", QtCore.Qt.PenStyle.DotLine)
        dash_dot_line = getattr(QtCore.Qt, "DashDotLine", QtCore.Qt.PenStyle.DashDotLine)
        raw_curve = self.raw_plot.plot(
            [0] * self.sample_count,
            pen=pg.mkPen(color=color, width=2),
            name=f"R{index}",
        )
        baseline_curve = self.raw_plot.plot(
            [0] * self.sample_count,
            pen=pg.mkPen(color=color, width=1, style=dash_line),
            name=f"B{index}",
        )
        signal_curve = self.signal_plot.plot(
            [0] * self.sample_count,
            pen=pg.mkPen(color=color, width=2),
            name=f"S{index}",
        )
        fast_k_curve = self.k_plot.plot(
            [0] * self.sample_count,
            pen=pg.mkPen(color=color, width=2, style=dot_line),
            name=f"FK{index}",
        )
        slow_k_curve = self.k_plot.plot(
            [0] * self.sample_count,
            pen=pg.mkPen(color=color, width=2, style=dash_dot_line),
            name=f"SK{index}",
        )
        fast_k_curve.setVisible(False)
        slow_k_curve.setVisible(False)
        self.raw_curves.append(raw_curve)
        self.baseline_curves.append(baseline_curve)
        self.signal_curves.append(signal_curve)
        self.fast_k_curves.append(fast_k_curve)
        self.slow_k_curves.append(slow_k_curve)

    def _populate_table(self):
        for index in range(CHANNEL_COUNT):
            self._create_table_row(index)

    def _create_table_row(self, index):
        align_center = getattr(QtCore.Qt, "AlignCenter", QtCore.Qt.AlignmentFlag.AlignCenter)
        state_label = self._make_state_label()
        self.state_value_labels.append(state_label)
        self.table.setCellWidget(index, 0, state_label)

        channel_item = QtWidgets.QTableWidgetItem(f"CH{index}")
        channel_item.setTextAlignment(align_center)
        self.table.setItem(index, 1, channel_item)

        live_noise_label = self._make_value_label()
        live_noise_label.setText("0.00" if 4 <= index <= 7 else "--")
        live_noise_label.setToolTip("上位机根据最近 64 帧 Raw 计算的总体标准差")
        self.live_noise_labels.append(live_noise_label)
        self.table.setCellWidget(index, 2, live_noise_label)

        checked = index == min(7, CHANNEL_COUNT - 1)
        raw_checkbox = self._make_table_checkbox(checked)
        baseline_checkbox = self._make_table_checkbox(checked)
        signal_checkbox = self._make_table_checkbox(checked)
        fast_k_checkbox = self._make_table_checkbox(checked)
        slow_k_checkbox = self._make_table_checkbox(checked)
        self.raw_checkboxes.append(raw_checkbox)
        self.baseline_checkboxes.append(baseline_checkbox)
        self.signal_checkboxes.append(signal_checkbox)
        self.fast_k_checkboxes.append(fast_k_checkbox)
        self.slow_k_checkboxes.append(slow_k_checkbox)
        self.table.setCellWidget(index, 3, raw_checkbox)
        self.table.setCellWidget(index, 4, baseline_checkbox)
        self.table.setCellWidget(index, 5, signal_checkbox)
        self.table.setCellWidget(index, 6, fast_k_checkbox)
        self.table.setCellWidget(index, 7, slow_k_checkbox)

        raw_label = self._make_value_label()
        baseline_label = self._make_value_label()
        signal_label = self._make_value_label()
        fast_k_label = self._make_value_label()
        slow_k_label = self._make_value_label()
        noise_label = self._make_value_label()
        self.raw_value_labels.append(raw_label)
        self.baseline_value_labels.append(baseline_label)
        self.signal_value_labels.append(signal_label)
        self.fast_k_value_labels.append(fast_k_label)
        self.slow_k_value_labels.append(slow_k_label)
        self.noise_value_labels.append(noise_label)
        self.table.setCellWidget(index, 8, raw_label)
        self.table.setCellWidget(index, 9, baseline_label)
        self.table.setCellWidget(index, 10, signal_label)
        self.table.setCellWidget(index, 11, fast_k_label)
        self.table.setCellWidget(index, 12, slow_k_label)
        self.table.setCellWidget(index, 13, noise_label)

    def _create_channel_4567_signal_sum_row(self):
        row = CHANNEL_COUNT
        align_center = getattr(QtCore.Qt, "AlignCenter", QtCore.Qt.AlignmentFlag.AlignCenter)
        self.table.setCellWidget(row, 0, self._make_state_label())
        channel_item = QtWidgets.QTableWidgetItem("CH4+5+6+7")
        channel_item.setTextAlignment(align_center)
        self.table.setItem(row, 1, channel_item)
        live_noise_label = self._make_value_label()
        live_noise_label.setText("--")
        self.table.setCellWidget(row, 2, live_noise_label)

        raw_checkbox = self._make_table_checkbox(False)
        baseline_checkbox = self._make_table_checkbox(False)
        fast_k_checkbox = self._make_table_checkbox(False)
        slow_k_checkbox = self._make_table_checkbox(False)
        raw_checkbox.checkbox.setEnabled(False)
        baseline_checkbox.checkbox.setEnabled(False)
        fast_k_checkbox.checkbox.setEnabled(False)
        slow_k_checkbox.checkbox.setEnabled(False)
        self.channel_4567_signal_sum_checkbox = self._make_table_checkbox(True)
        self.table.setCellWidget(row, 3, raw_checkbox)
        self.table.setCellWidget(row, 4, baseline_checkbox)
        self.table.setCellWidget(row, 5, self.channel_4567_signal_sum_checkbox)
        self.table.setCellWidget(row, 6, fast_k_checkbox)
        self.table.setCellWidget(row, 7, slow_k_checkbox)

        for column in (8, 9, 11, 12, 13):
            self.table.setCellWidget(row, column, self._make_value_label())
        self.channel_4567_signal_sum_value_label = self._make_value_label()
        self.table.setCellWidget(row, 10, self.channel_4567_signal_sum_value_label)

    def _ensure_channel_count(self, channel_count):
        while len(self.raw_curves) < channel_count:
            self._create_channel_curves(len(self.raw_curves))

        while self.table.rowCount() < channel_count:
            row = self.table.rowCount()
            self.table.insertRow(row)
            self._create_table_row(row)

        for index in range(len(self.raw_curves)):
            active = index < channel_count
            self.raw_curves[index].setVisible(active and self.raw_checkboxes[index].checkbox.isChecked())
            self.baseline_curves[index].setVisible(active and self.baseline_checkboxes[index].checkbox.isChecked())
            self.signal_curves[index].setVisible(active and self.signal_checkboxes[index].checkbox.isChecked())
            self.fast_k_curves[index].setVisible(active and self.fast_k_checkboxes[index].checkbox.isChecked())
            self.slow_k_curves[index].setVisible(active and self.slow_k_checkboxes[index].checkbox.isChecked())
            if index < self.table.rowCount():
                self.table.setRowHidden(index, not active)

        self.channel_count = channel_count

    def _make_table_checkbox(self, checked):
        checkbox = QtWidgets.QCheckBox()
        checkbox.setChecked(checked)
        checkbox.stateChanged.connect(self.on_channel_visibility_changed)
        wrapper = QtWidgets.QWidget()
        layout = QtWidgets.QHBoxLayout(wrapper)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addStretch(1)
        layout.addWidget(checkbox)
        layout.addStretch(1)
        wrapper.checkbox = checkbox
        return wrapper

    def _make_value_label(self):
        label = QtWidgets.QLabel("0")
        align_center = getattr(QtCore.Qt, "AlignCenter", QtCore.Qt.AlignmentFlag.AlignCenter)
        label.setAlignment(align_center)
        label.setObjectName("ValueLabel")
        return label

    def _make_state_label(self):
        label = QtWidgets.QLabel("IDLE")
        align_center = getattr(QtCore.Qt, "AlignCenter", QtCore.Qt.AlignmentFlag.AlignCenter)
        label.setAlignment(align_center)
        label.setObjectName("StateLabel")
        label.setMinimumWidth(72)
        self._apply_state_label_style(label, 0)
        return label

    def _apply_style(self):
        self.setStyleSheet("""
            QMainWindow, QWidget {
                background: #05070a;
                color: #d9e2ef;
                font-family: "Segoe UI", "Microsoft YaHei";
                font-size: 14px;
            }
            QFrame#ControlPanel {
                background: #11151c;
                border: 1px solid #27313f;
                border-radius: 8px;
            }
            QTabWidget#ControlTabs::pane {
                border: 1px solid #27313f;
                border-radius: 6px;
                background: #0b0f15;
            }
            QTabWidget#ControlTabs QTabBar::tab {
                background: #151c26;
                color: #8fa2b7;
                border: 1px solid #27313f;
                border-bottom: 0;
                padding: 8px 14px;
                margin-right: 2px;
                font-weight: 700;
            }
            QTabWidget#ControlTabs QTabBar::tab:selected {
                background: #0a1b24;
                color: #57d5ff;
                border-color: #2398c3;
            }
            QTabWidget#ControlTabs QTabBar::tab:hover {
                color: #ffffff;
            }
            QLabel#StatusLabel {
                color: #e8eef7;
                font-weight: 600;
            }
            QFrame#RxFpsPanel {
                background: #0a1b24;
                border: 2px solid #2398c3;
                border-radius: 8px;
            }
            QLabel#RxFpsTitle {
                color: #91dff9;
                border: 0;
                font-size: 13px;
                font-weight: 800;
            }
            QLabel#RxFpsValue {
                color: #57d5ff;
                border: 0;
                font-family: "Cascadia Mono", "Consolas";
                font-size: 32px;
                font-weight: 900;
            }
            QLabel#RxFpsNote {
                color: #7f9bad;
                border: 0;
                font-size: 11px;
            }
            QLabel#ValueLabel {
                color: #e8eef7;
                font-weight: 600;
            }
            QLabel#StateLabel {
                font-weight: 800;
                padding: 3px 8px;
                border-radius: 5px;
            }
            QTableWidget#ChannelTable {
                background: #0b0f15;
                border: 1px solid #27313f;
                gridline-color: #27313f;
                color: #d9e2ef;
            }
            QHeaderView::section {
                background: #18202b;
                color: #ffffff;
                border: 0;
                padding: 5px;
                font-weight: 700;
            }
            QCheckBox {
                spacing: 8px;
                color: #d9e2ef;
            }
            QCheckBox::indicator {
                width: 16px;
                height: 16px;
                border-radius: 3px;
                border: 1px solid #536173;
                background: #05070a;
            }
            QCheckBox::indicator:checked {
                background: #57d5ff;
                border: 1px solid #57d5ff;
            }
            QSpinBox, QDoubleSpinBox {
                background: #05070a;
                color: #d9e2ef;
                border: 1px solid #536173;
                border-radius: 6px;
                padding: 4px 6px;
            }
            QSlider::groove:horizontal {
                height: 6px;
                background: #27313f;
                border-radius: 3px;
            }
            QSlider::handle:horizontal {
                width: 14px;
                margin: -5px 0;
                border-radius: 7px;
                background: #57d5ff;
            }
            QComboBox {
                background: #05070a;
                color: #d9e2ef;
                border: 1px solid #536173;
                border-radius: 6px;
                padding: 4px 6px;
            }
            QComboBox::drop-down {
                border: 0;
                width: 22px;
            }
            QPushButton {
                background: #e8eef7;
                color: #11151c;
                border: 0;
                border-radius: 6px;
                padding: 7px 10px;
                font-weight: 600;
            }
            QPushButton:hover {
                background: #ffffff;
            }
            QPushButton:pressed {
                background: #c8d4e6;
            }
        """)

    def _state_display(self, state):
        names = {
            0: "IDLE",
            1: "RISING",
            2: "ACTIVE",
            3: "FALLING",
            4: "SLOW BACK",
            5: "ZERO REBASE",
            6: "FLOATING",
        }
        colors = {
            0: ("#1b2430", "#9fb0c4", "#344255"),
            1: ("#063b4a", "#57d5ff", "#1284a6"),
            2: ("#083f27", "#76e36f", "#1f8a48"),
            3: ("#4a1621", "#ff6b8a", "#9b2c43"),
            4: ("#4c123f", "#ff80df", "#a62d88"),
            5: ("#4a2c08", "#ffc857", "#a76b16"),
            6: ("#263f19", "#b8f26d", "#5c9135"),
        }
        state = int(state)
        return names.get(state, f"UNK {state}"), colors.get(state, ("#35263f", "#d8b4ff", "#6d4a85"))

    def _apply_state_label_style(self, label, state):
        _name, (background, foreground, border) = self._state_display(state)
        label.setStyleSheet(
            f"background: {background}; color: {foreground}; border: 1px solid {border};"
        )

    def _set_state_label(self, index, state):
        state = int(state)
        name, _colors = self._state_display(state)
        label = self.state_value_labels[index]
        if label.property("channelState") == state:
            return
        label.setProperty("channelState", state)
        label.setText(name)
        self._apply_state_label_style(label, state)

    def _update_raw_plot_state_regions(self, state_history):
        state_signature = tuple(int(state) for state in state_history)
        if state_signature == self._raw_state_history_cache:
            self._position_raw_state_labels()
            return
        self._raw_state_history_cache = state_signature

        if not state_history:
            for region in self._raw_state_regions:
                self.raw_plot.removeItem(region)
            for label in self._raw_state_labels:
                self.raw_plot.removeItem(label)
            self._raw_state_regions.clear()
            self._raw_state_region_states.clear()
            self._raw_state_labels.clear()
            return

        colors = {
            0: (18, 24, 31, 45),
            1: (8, 103, 132, 85),
            2: (20, 114, 62, 80),
            3: (145, 31, 57, 90),
            4: (170, 34, 137, 110),
            5: (165, 98, 16, 110),
        }

        runs = []
        start = 0
        current_state = state_signature[0]
        for position in range(1, len(state_signature) + 1):
            next_state = state_signature[position] if position < len(state_signature) else None
            if next_state == current_state:
                continue

            runs.append((start - 0.5, position - 0.5, current_state))
            start = position
            current_state = next_state

        for index, (left, right, state) in enumerate(runs):
            if index >= len(self._raw_state_regions):
                region = pg.LinearRegionItem(
                    values=(left, right),
                    orientation="vertical",
                    movable=False,
                    pen=pg.mkPen(None),
                )
                region.setZValue(-20)
                self.raw_plot.addItem(region)
                self._raw_state_regions.append(region)
                self._raw_state_region_states.append(None)

                label = pg.TextItem(anchor=(0.5, 0.0), ensureInBounds=False)
                label.setZValue(30)
                self.raw_plot.addItem(label)
                self._raw_state_labels.append(label)
            else:
                region = self._raw_state_regions[index]
                region.setRegion((left, right))

            if self._raw_state_region_states[index] != state:
                region.setBrush(pg.mkBrush(*colors.get(state, (90, 45, 115, 90))))
                self._raw_state_region_states[index] = state

                name, (background, foreground, border) = self._state_display(state)
                self._raw_state_labels[index].setHtml(
                    f"<div style='background-color:{background}; color:{foreground}; "
                    f"border:1px solid {border}; padding:2px 5px; "
                    f"font-size:9pt; font-weight:700;'>{name}</div>"
                )

        while len(self._raw_state_regions) > len(runs):
            region = self._raw_state_regions.pop()
            self._raw_state_region_states.pop()
            self.raw_plot.removeItem(region)

            label = self._raw_state_labels.pop()
            self.raw_plot.removeItem(label)

        self._position_raw_state_labels()

    def _position_raw_state_labels(self):
        if not self._raw_state_labels:
            return

        _x_range, y_range = self.raw_plot.getViewBox().viewRange()
        y_min, y_max = y_range
        y_position = y_max - ((y_max - y_min) * 0.015)

        for region, label in zip(self._raw_state_regions, self._raw_state_labels):
            left, right = region.getRegion()
            label.setPos((left + right) * 0.5, y_position)

    def _raw_y_range(self):
        return self.raw_y_min, self.raw_y_max

    def update_window_title(self):
        port = self.current_port or "-"
        title = (
            f"Algorithm Signal Monitor | RX Data FPS: {self.rx_fps:.1f} | "
            f"GUI Target: {GUI_REFRESH_HZ} Hz | Frames: {self.total_frames} | CH: {self.channel_count} | "
            f"Port: {port} | Baud: {BAUD_RATE}"
        )
        if title == self._window_title_text:
            return
        self._window_title_text = title
        self.setWindowTitle(title)

    def _update_rx_fps_display(self, rx_fps):
        display_text = f"{rx_fps:.1f} FPS"
        if display_text == self._rx_fps_display_text:
            return
        self._rx_fps_display_text = display_text
        self.rx_fps_value_label.setText(display_text)

    @Slot()
    def browse_firmware(self):
        current_path = Path(self.firmware_path_edit.text().strip())
        initial_path = current_path if current_path.exists() else DEFAULT_FIRMWARE_PATH
        selected_path, _selected_filter = QtWidgets.QFileDialog.getOpenFileName(
            self,
            "Select firmware",
            str(initial_path),
            "Firmware (*.hex *.cyacd2);;HEX (*.hex);;CYACD2 (*.cyacd2);;All files (*.*)",
        )
        if selected_path:
            self.firmware_path_edit.setText(selected_path)

    @Slot()
    def start_firmware_upgrade(self):
        if self._upgrade_in_progress:
            return

        selected_path = self.firmware_path_edit.text().strip()
        if not selected_path:
            QtWidgets.QMessageBox.warning(self, "Firmware required", "请先选择固件文件。")
            return

        port = self.current_port or self.port_combo.currentData()
        if not port:
            self.refresh_ports()
            port = self.current_port or self.port_combo.currentData()
        if not port:
            QtWidgets.QMessageBox.warning(self, "Port required", "没有可用于升级的串口。")
            return

        try:
            image_path = resolve_dfu_image_path(selected_path)
            image = parse_cyacd2(image_path)
        except (OSError, ValueError) as exc:
            QtWidgets.QMessageBox.critical(self, "Firmware error", str(exc))
            self.status_label.setText(f"固件检查失败: {exc}")
            return

        was_connected = self.reader is not None
        if was_connected:
            self.disconnect_serial()

        self._upgrade_in_progress = True
        self._upgrade_reconnect_port = port if was_connected else None
        self._upgrade_reconnect_attempts = 0
        self._set_upgrade_controls_busy(True)
        self.upgrade_progress.setValue(0)
        self.status_label.setText(
            f"准备升级: {image.path.name}，{len(image.rows)} rows / {image.bytes_total} bytes"
        )

        worker = DfuUpgradeThread(port, BAUD_RATE, image, self)
        worker.status_changed.connect(self.on_dfu_status_changed)
        worker.progress_changed.connect(self.on_dfu_progress_changed)
        worker.completed.connect(self.on_dfu_completed)
        worker.finished.connect(self.on_dfu_worker_finished)
        worker.finished.connect(worker.deleteLater)
        self.dfu_worker = worker

        # 给监控线程和 Windows 串口驱动一点时间完成句柄释放。
        QtCore.QTimer.singleShot(150, worker.start)

    def _set_upgrade_controls_busy(self, busy):
        self.firmware_path_edit.setEnabled(not busy)
        self.firmware_browse_button.setEnabled(not busy)
        self.upgrade_button.setEnabled(not busy)
        self.connect_button.setEnabled(not busy and self.current_port is not None)
        self.scan_button.setEnabled(not busy)
        self.port_combo.setEnabled(not busy and self.reader is None)
        self.output_mode_combo.setEnabled(not busy)
        self.recal_button.setEnabled(not busy and self.reader is not None)
        self.nsub_apply_button.setEnabled(not busy and self.reader is not None)
        self.record_button.setEnabled(
            not busy and (self.reader is not None or self.data_recorder.is_recording)
        )

    @Slot(str)
    def on_dfu_status_changed(self, message):
        self.status_label.setText(message)

    @Slot(int, int)
    def on_dfu_progress_changed(self, completed, total):
        percent = 0 if total <= 0 else int(completed * 100 / total)
        self.upgrade_progress.setValue(percent)
        self.upgrade_progress.setFormat(f"DFU {percent}% ({completed}/{total})")

    @Slot(bool, str)
    def on_dfu_completed(self, succeeded, message):
        self._upgrade_in_progress = False
        self._set_upgrade_controls_busy(False)

        if not succeeded:
            self._upgrade_reconnect_port = None
            self.status_label.setText(f"升级失败: {message}")
            QtWidgets.QMessageBox.critical(self, "DFU failed", message)
            return

        self.upgrade_progress.setValue(100)
        self.status_label.setText(message)
        if self._upgrade_reconnect_port:
            self._upgrade_reconnect_attempts = 20
            self._set_upgrade_controls_busy(True)
            self.status_label.setText("升级完成，等待设备启动并自动重连...")
            QtCore.QTimer.singleShot(1200, self._attempt_upgrade_reconnect)

    @Slot()
    def on_dfu_worker_finished(self):
        self.dfu_worker = None

    def _attempt_upgrade_reconnect(self):
        port = self._upgrade_reconnect_port
        if not port or self.reader is not None:
            return

        if self._upgrade_reconnect_attempts <= 0:
            self._upgrade_reconnect_port = None
            self._set_upgrade_controls_busy(False)
            self.status_label.setText("升级完成，但自动重连超时；请点击 Connect。")
            return

        self._upgrade_reconnect_attempts -= 1
        ports, _message = self.scanner.list_ports()
        available_ports = [device for device, _text in ports]
        if port not in available_ports:
            self.status_label.setText(
                f"升级完成，等待串口 {port} 重新出现... "
                f"({self._upgrade_reconnect_attempts} retries)"
            )
            QtCore.QTimer.singleShot(500, self._attempt_upgrade_reconnect)
            return

        self.refresh_ports()
        self._set_upgrade_controls_busy(True)
        self.status_label.setText(f"升级完成，正在自动重连 {port}...")
        self.connect_serial(port)

    @Slot()
    def refresh_ports(self):
        if self.reader is not None:
            return
        ports, message = self.scanner.list_ports()
        selected_port = self.current_port

        self.port_combo.blockSignals(True)
        self.port_combo.clear()
        for port, text in ports:
            self.port_combo.addItem(text, port)
            if selected_port is None and TARGET_PORT_NAME.lower() in text.lower():
                selected_port = port

        if selected_port is not None:
            index = self.port_combo.findData(selected_port)
            if index >= 0:
                self.port_combo.setCurrentIndex(index)
                self.current_port = selected_port
            else:
                self.current_port = None
        elif ports:
            self.port_combo.setCurrentIndex(0)
            self.current_port = self.port_combo.currentData()
        else:
            self.current_port = None

        self.port_combo.blockSignals(False)
        self.connect_button.setEnabled(self.current_port is not None)
        self.status_text = message
        self.status_label.setText(self.status_text)
        self.update_window_title()

    @Slot()
    def _auto_connect_on_startup(self):
        if self._startup_auto_connect_done:
            return
        self._startup_auto_connect_done = True

        self.refresh_ports()

        selected_text = self.port_combo.currentText()
        selected_port = self.port_combo.currentData()
        if (
            self.reader is None
            and selected_port is not None
            and TARGET_PORT_NAME.lower() in selected_text.lower()
        ):
            self.connect_serial(selected_port)
        elif self.reader is None:
            self.status_text = f"未找到 {TARGET_PORT_NAME}，请检查串口连接"
            self.status_label.setText(self.status_text)
            self.update_window_title()

        if self.motor_control_widget is not None:
            self.motor_control_widget.connect_can()

    @Slot()
    def toggle_connection(self):
        if self.reader is None:
            port = self.port_combo.currentData()
            if port is None:
                self.refresh_ports()
                port = self.port_combo.currentData()
            if port is None:
                self.status_label.setText("No serial port selected")
                return
            self.connect_serial(port)
        else:
            self.disconnect_serial()

    def connect_serial(self, port):
        self.current_port = port
        self.port_combo.setEnabled(False)
        self.scan_button.setEnabled(False)
        self.recal_button.setEnabled(False)
        self.status_label.setText("Connecting: " + port)
        self.reader = SerialReaderThread(port, self.data_buffer, BAUD_RATE, self, self.data_recorder)
        self.reader.state_changed.connect(self.on_serial_state_changed)
        self.reader.stream_started.connect(self.send_output_mode_command)
        self.reader.command_ack.connect(self.on_command_ack)
        self.reader.nsub_status.connect(self.on_nsub_status)
        self.reader.matrix_config_status.connect(self.on_matrix_config_status)
        self.reader.live_noise.connect(self.on_live_noise)
        self.reader.finished.connect(self.on_reader_finished)
        self.reader.start()

    def disconnect_serial(self):
        if self.reader is not None:
            reader = self.reader
            self.reader = None
            reader.stop()
            reader.wait(1000)
        self._stop_recording()
        self.connect_button.setText("Connect")
        self.port_combo.setEnabled(True)
        self.scan_button.setEnabled(True)
        self.recal_button.setEnabled(False)
        self.nsub_apply_button.setEnabled(False)
        self.update_window_title()

    @Slot()
    def send_recalibration_command(self):
        if self.reader is None or not self.reader.send_recalibration():
            self.status_label.setText("Recalibration command failed: not connected")
            return
        self.status_label.setText("Sent recalibration command")

    @Slot()
    def apply_nsub_tier(self):
        nsub = int(self.nsub_tier_combo.value())
        tx_clk_div = int(self.tx_clk_div_input.value())
        ref_cdac = int(self.ref_cdac_input.value())
        if tx_clk_div & 1:
            self.status_label.setText("Tx clock divider 必须是偶数")
            return
        if self.reader is None or not self.reader.set_matrix_config(nsub, tx_clk_div, ref_cdac):
            self.status_label.setText("Nsub 设置失败：串口未连接")
            return
        self._nsub_status_poll_attempts = 20
        self.nsub_status_label.setText("CH4～CH7 参数正在应用（仅 RAM）")
        self.status_label.setText(
            f"已发送 CH4～CH7 Nsub={nsub}, TxDiv={tx_clk_div}, RefCDAC={ref_cdac} 请求")
        QtCore.QTimer.singleShot(150, self.request_nsub_status)

    @Slot()
    def request_nsub_status(self):
        if self.reader is None:
            return
        if not self.reader.get_matrix_config():
            self.nsub_status_label.setText("当前 Nsub：状态查询失败")

    @Slot(object)
    def on_matrix_config_status(self, frame):
        result_text = {0: "成功", 1: "参数非法", 2: "写入失败", 3: "回读失败"}.get(
            int(frame["result"]), f"错误 {frame['result']}")
        self.nsub_status_label.setText(
            f"CH4～CH7：Nsub={frame['actual_nsub']}，Tx Div={frame['actual_tx_clk_div']}，"
            f"Ref CDAC={frame['actual_ref_cdac']}；{result_text}"
            + ("，处理中" if frame["pending"] else "") + "；仅 RAM")
        if not frame["pending"]:
            if self.reader is not None:
                self.reader.reset_live_noise()
            self.nsub_tier_combo.setValue(int(frame["actual_nsub"]))
            self.tx_clk_div_input.setValue(int(frame["actual_tx_clk_div"]))
            self.ref_cdac_input.setValue(int(frame["actual_ref_cdac"]))
        if frame["pending"] and self._nsub_status_poll_attempts > 0:
            self._nsub_status_poll_attempts -= 1
            QtCore.QTimer.singleShot(100, self.request_nsub_status)

    @Slot(object)
    def on_live_noise(self, frame):
        for index, value in enumerate(frame["noise"]):
            channel = index + 4
            if channel < len(self.live_noise_labels):
                self.live_noise_labels[channel].setText(f"{float(value):.2f}")

    @Slot(object)
    def on_nsub_status(self, frame):
        actual = [int(value) for value in frame["actual_nsub"]]
        groups = []
        start = 0
        while start < len(actual):
            end = start
            while end + 1 < len(actual) and actual[end + 1] == actual[start]:
                end += 1
            channel_name = f"CH{start}" if start == end else f"CH{start}～CH{end}"
            groups.append(f"{channel_name}={actual[start]}")
            start = end + 1

        result_text = {
            0: "成功",
            1: "非法档位",
            2: "写入失败",
            3: "回读失败",
        }.get(int(frame["result"]), f"错误 {frame['result']}")
        pending_text = "，处理中" if frame["pending"] else ""
        self.nsub_status_label.setText(
            f"当前 Nsub：{'，'.join(groups)}；结果={result_text}{pending_text}；仅 RAM"
        )

        if frame["pending"] and self._nsub_status_poll_attempts > 0:
            self._nsub_status_poll_attempts -= 1
            QtCore.QTimer.singleShot(100, self.request_nsub_status)
        else:
            self._nsub_status_poll_attempts = 0

    @Slot()
    def toggle_recording(self):
        if self.data_recorder.is_recording:
            self._stop_recording()
            return

        try:
            if not self.data_recorder.start():
                return
        except OSError as exc:
            self.status_label.setText(f"Failed to start saving: {exc}")
            return

        self.record_button.setText("Stop Save")
        self.status_label.setText("Saving all parsed serial data...")

    def _stop_recording(self):
        if not self.data_recorder.is_recording:
            return

        try:
            output_path, row_count = self.data_recorder.stop()
        except (OSError, ValueError, json.JSONDecodeError) as exc:
            self.status_label.setText(f"Failed to save CSV: {exc}")
        else:
            self.status_label.setText(f"Saved {row_count} frames: {output_path}")
        finally:
            self.record_button.setText("Start Save")

    @Slot(int)
    def on_output_mode_changed(self, _index):
        debug_mode = self.output_mode_combo.currentData() == OUTPUT_MODE_DEBUG
        self.run_force_panel.setVisible(not debug_mode)
        self.force_vector_checkbox.setEnabled(debug_mode)
        self.on_force_vector_visibility_changed(0)
        if self.reader is not None:
            self.send_output_mode_command()

    def send_output_mode_command(self):
        mode = self.output_mode_combo.currentData()
        if self.reader is None or not self.reader.send_output_mode(mode):
            self.status_label.setText("Output mode command failed: not connected")
            return
        self.status_label.setText("Output mode: " + self.output_mode_combo.currentText())

    @Slot(bool, str)
    def on_serial_state_changed(self, connected, message):
        self.status_text = message
        self.status_label.setText(message)
        self.connect_button.setText("Disconnect" if connected else "Connect")
        self.recal_button.setEnabled(connected)
        self.nsub_apply_button.setEnabled(connected)
        self.record_button.setEnabled(connected or self.data_recorder.is_recording)

        if connected:
            self._nsub_status_poll_attempts = 1
            QtCore.QTimer.singleShot(150, self.request_nsub_status)

        if connected and self._upgrade_reconnect_port:
            port = self._upgrade_reconnect_port
            self._upgrade_reconnect_port = None
            self._upgrade_reconnect_attempts = 0
            self._set_upgrade_controls_busy(False)
            self.status_text = f"升级完成，已自动重连: {port}"
            self.status_label.setText(self.status_text)

        self.update_window_title()

    @Slot(int)
    def on_command_ack(self, result):
        if result == 0:
            self.status_label.setText("Command acknowledged")
        else:
            self.status_label.setText(f"Command failed: result {result}")

    @Slot()
    def on_reader_finished(self):
        self._stop_recording()
        self.reader = None
        self.connect_button.setText("Connect")

        if self._upgrade_in_progress:
            self._set_upgrade_controls_busy(True)
            return

        if self._upgrade_reconnect_port:
            self._set_upgrade_controls_busy(True)
            self.status_label.setText("自动重连尚未成功，正在重试...")
            QtCore.QTimer.singleShot(500, self._attempt_upgrade_reconnect)
            return

        self.port_combo.setEnabled(True)
        self.scan_button.setEnabled(True)
        self.recal_button.setEnabled(False)
        self.nsub_apply_button.setEnabled(False)
        self.record_button.setEnabled(False)

    @Slot(int)
    def on_port_selection_changed(self, _index):
        self.current_port = self.port_combo.currentData()
        self.update_window_title()

    @Slot(int)
    def on_channel_visibility_changed(self, _state):
        for index in range(len(self.raw_curves)):
            active = index < self.channel_count
            self.raw_curves[index].setVisible(active and self.raw_checkboxes[index].checkbox.isChecked())
            self.baseline_curves[index].setVisible(active and self.baseline_checkboxes[index].checkbox.isChecked())
            self.signal_curves[index].setVisible(active and self.signal_checkboxes[index].checkbox.isChecked())
            self.fast_k_curves[index].setVisible(active and self.fast_k_checkboxes[index].checkbox.isChecked())
            self.slow_k_curves[index].setVisible(active and self.slow_k_checkboxes[index].checkbox.isChecked())
        if self.channel_4567_signal_sum_curve is not None and self.channel_4567_signal_sum_checkbox is not None:
            self.channel_4567_signal_sum_curve.setVisible(self.channel_4567_signal_sum_checkbox.checkbox.isChecked())
        if self.k_auto_checkbox.isChecked():
            self.k_plot.enableAutoRange(axis="y", enable=True)
        self._last_snapshot_version = -1

    @Slot(int)
    def on_history_length_changed(self, value):
        self.sample_count = value
        self._plot_x_values = list(range(value))
        self.data_buffer.set_sample_count(value)
        self.raw_plot.setXRange(0, value - 1)
        self.k_plot.setXRange(0, value - 1)
        self.signal_plot.setXRange(0, value - 1)

    @Slot(int)
    def on_state_background_channel_changed(self, _index):
        self._raw_state_history_cache = None
        self._last_snapshot_version = -1
        self.refresh_plots()

    @Slot(int)
    def on_raw_y_axis_changed(self, _value):
        if self.raw_auto_checkbox.isChecked():
            self.raw_y_min_input.setEnabled(False)
            self.raw_y_max_input.setEnabled(False)
            self.raw_y_apply_button.setEnabled(False)
            self.raw_plot.enableAutoRange(axis="y")
        else:
            self.raw_y_min_input.setEnabled(True)
            self.raw_y_max_input.setEnabled(True)
            self.raw_y_apply_button.setEnabled(True)
            self.raw_plot.disableAutoRange(axis="y")
            raw_min, raw_max = self._raw_y_range()
            self.raw_plot.setYRange(raw_min, raw_max)
        self._position_raw_state_labels()

    @Slot()
    def on_raw_y_range_apply(self):
        raw_min = self.raw_y_min_input.value()
        raw_max = self.raw_y_max_input.value()

        if raw_min >= raw_max:
            self.status_label.setText("Raw Y range invalid: min must be less than max")
            return

        self.raw_y_min = raw_min
        self.raw_y_max = raw_max
        if not self.raw_auto_checkbox.isChecked():
            self.raw_plot.disableAutoRange(axis="y")
            self.raw_plot.setYRange(self.raw_y_min, self.raw_y_max)
        self._position_raw_state_labels()
        self.status_label.setText(f"Raw Y range applied: {self.raw_y_min}..{self.raw_y_max}")

    @Slot(int)
    def on_k_y_axis_changed(self, _value):
        if self.k_auto_checkbox.isChecked():
            self.k_y_min_input.setEnabled(False)
            self.k_y_max_input.setEnabled(False)
            self.k_y_apply_button.setEnabled(False)
            self.k_plot.enableAutoRange(axis="y")
        else:
            self.k_y_min_input.setEnabled(True)
            self.k_y_max_input.setEnabled(True)
            self.k_y_apply_button.setEnabled(True)
            self.k_plot.disableAutoRange(axis="y")
            self.k_plot.setYRange(self.k_y_min, self.k_y_max)

    @Slot()
    def on_k_y_range_apply(self):
        k_min = self.k_y_min_input.value()
        k_max = self.k_y_max_input.value()

        if k_min >= k_max:
            self.status_label.setText("K Y range invalid: min must be less than max")
            return

        self.k_y_min = k_min
        self.k_y_max = k_max
        if not self.k_auto_checkbox.isChecked():
            self.k_plot.disableAutoRange(axis="y")
            self.k_plot.setYRange(self.k_y_min, self.k_y_max)
        self.status_label.setText(f"K Y range applied: {self.k_y_min:.2f}..{self.k_y_max:.2f} %/s")

    @Slot(int)
    def on_signal_y_axis_changed(self, _value):
        if self.signal_auto_checkbox.isChecked():
            self.signal_y_max_input.setEnabled(False)
            self.signal_plot.enableAutoRange(axis="y")
        else:
            self.signal_y_max_input.setEnabled(True)
            self.signal_plot.disableAutoRange(axis="y")
            self.signal_plot.setYRange(0, self.signal_y_max_input.value())

    @Slot(int)
    def on_force_vector_visibility_changed(self, _state):
        visible = (
            self.output_mode_combo.currentData() == OUTPUT_MODE_DEBUG
            and self.force_vector_checkbox.isChecked()
        )
        self.force_vector_scroll.setVisible(visible)
        if visible:
            self._last_snapshot_version = -1
            self.refresh_plots()

    @Slot(float)
    def on_force_confidence_threshold_changed(self, value):
        self.force_vector_panel.set_confidence_threshold(value)
        self.finger_pad_force_vector_panel.set_confidence_threshold(value)

    @Slot(int)
    def on_force_length_scale_slider_changed(self, value):
        scale = value / 100.0
        if abs(self.force_length_scale_input.value() - scale) > 0.001:
            self.force_length_scale_input.blockSignals(True)
            self.force_length_scale_input.setValue(scale)
            self.force_length_scale_input.blockSignals(False)
        self.force_vector_panel.set_length_scale(scale)
        self.finger_pad_force_vector_panel.set_length_scale(scale)

    @Slot(float)
    def on_force_length_scale_input_changed(self, value):
        slider_value = int(round(value * 100.0))
        if self.force_length_scale_slider.value() != slider_value:
            self.force_length_scale_slider.blockSignals(True)
            self.force_length_scale_slider.setValue(slider_value)
            self.force_length_scale_slider.blockSignals(False)
        self.force_vector_panel.set_length_scale(value)
        self.finger_pad_force_vector_panel.set_length_scale(value)

    @Slot()
    def refresh_plots(self):
        raw, baseline, signal, fast_k_percent, slow_k_percent, channel_4567_signal_sum, noise, states, state_history, rx_fps, total_frames, sample_count, channel_count, force_vector, finger_pad_force_vector, version = self.data_buffer.snapshot()

        self.rx_fps = rx_fps
        self.total_frames = total_frames
        self._update_rx_fps_display(rx_fps)
        self.update_window_title()

        if version == self._last_snapshot_version:
            return
        self._last_snapshot_version = version

        if sample_count != self.sample_count:
            self.sample_count = sample_count
            self._plot_x_values = list(range(sample_count))
            self.raw_plot.setXRange(0, sample_count - 1)
            self.k_plot.setXRange(0, sample_count - 1)
            self.signal_plot.setXRange(0, sample_count - 1)

        self._ensure_channel_count(channel_count)

        selected_state_channel = self.state_background_channel_combo.currentData()
        if selected_state_channel is not None:
            selected_state_channel = int(selected_state_channel)
            if 0 <= selected_state_channel < len(state_history):
                self._update_raw_plot_state_regions(state_history[selected_state_channel])

        for index in range(channel_count):
            if self.raw_checkboxes[index].checkbox.isChecked():
                self.raw_curves[index].setData(self._plot_x_values, raw[index])
            if self.baseline_checkboxes[index].checkbox.isChecked():
                self.baseline_curves[index].setData(self._plot_x_values, baseline[index])
            if self.signal_checkboxes[index].checkbox.isChecked():
                self.signal_curves[index].setData(self._plot_x_values, signal[index])
            if self.fast_k_checkboxes[index].checkbox.isChecked():
                self.fast_k_curves[index].setData(self._plot_x_values, fast_k_percent[index])
            if self.slow_k_checkboxes[index].checkbox.isChecked():
                self.slow_k_curves[index].setData(self._plot_x_values, slow_k_percent[index])
            self.raw_value_labels[index].setText(str(raw[index][-1]))
            self.baseline_value_labels[index].setText(str(baseline[index][-1]))
            self.signal_value_labels[index].setText(str(signal[index][-1]))
            self.fast_k_value_labels[index].setText(f"{fast_k_percent[index][-1]:.2f}")
            self.slow_k_value_labels[index].setText(f"{slow_k_percent[index][-1]:.2f}")
            self.noise_value_labels[index].setText(str(noise[index]))
            self._set_state_label(index, states[index])

        if self.channel_4567_signal_sum_checkbox.checkbox.isChecked():
            self.channel_4567_signal_sum_curve.setData(self._plot_x_values, channel_4567_signal_sum)
        self.channel_4567_signal_sum_value_label.setText(str(channel_4567_signal_sum[-1]))

        if self.output_mode_combo.currentData() == OUTPUT_MODE_RUN:
            run_force = force_vector if force_vector and force_vector.get("source") == "run" else None
            run_finger_pad_force = (
                finger_pad_force_vector
                if finger_pad_force_vector and finger_pad_force_vector.get("source") == "run"
                else None
            )
            self.run_force_widget.set_vector(run_force)
            self.run_finger_pad_force_widget.set_vector(run_finger_pad_force)

        if (
            self.output_mode_combo.currentData() == OUTPUT_MODE_DEBUG
            and self.force_vector_checkbox.isChecked()
        ):
            debug_force = force_vector if force_vector and force_vector.get("source") == "debug" else None
            debug_finger_pad_force = (
                finger_pad_force_vector
                if finger_pad_force_vector and finger_pad_force_vector.get("source") == "debug"
                else None
            )
            self.force_vector_panel.set_vector(debug_force)
            self.finger_pad_force_vector_panel.set_vector(debug_finger_pad_force)
