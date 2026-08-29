"""Compact Qt motor controls embedded in the algorithm monitor."""

from __future__ import annotations

import json
import os
import sys
import threading
import time
import traceback
from datetime import datetime
from pathlib import Path

from qt_compat import QtCore, QtWidgets, Signal, Slot
from motor_auto_test import (
    MotorAutoTestCancelled,
    MotorAutoTestConfig,
    MotorAutoTester,
    RandomPressTestRunner,
    RepeatabilityTestRunner,
)
from step_moto_can_driver import PD42S1Config, PD42S1Motor


DEFAULT_SETTINGS = {
    "move_count_units": 1,
    "speed_counts_per_second": 25600,
    "wait_seconds": 1.0,
    "repeat_count": 5,
    "press_first": True,
    "auto_zero_step_deg": 5.0,
    "auto_max_step_deg": 10.0,
    "auto_contact_signal_threshold": 0,
    "auto_raw_limit": 60000,
    "auto_ready_lift_deg": 5.0,
    "auto_sensor_settle_seconds": 0.30,
    "auto_sensor_frame_timeout_seconds": 1.0,
    "auto_motor_position_timeout_seconds": 8.0,
    "auto_max_search_travel_deg": 720.0,
    "auto_confirmation_frames": 3,
    "random_test_rounds": 10,
    "random_test_min_angle_deg": 10,
    "random_test_max_angle_deg": 100,
    "random_test_hold_min_seconds": 1.0,
    "random_test_hold_max_seconds": 5.0,
    "random_test_release_observe_seconds": 15.0,
    "repeatability_count_units": 1,
}

POSITION_COUNT_UNIT = 4096
MOTOR_PROTOCOL_MIN_RPM = 1
MOTOR_PROTOCOL_MAX_RPM = 400


def rpm_to_counts_per_second(speed_rpm: int) -> int:
    return round(int(speed_rpm) * PD42S1Motor.COUNTS_PER_TURN / 60.0)


def counts_per_second_to_rpm(speed_counts_per_second: int) -> int:
    speed_rpm = round(
        int(speed_counts_per_second) * 60.0 / PD42S1Motor.COUNTS_PER_TURN
    )
    return max(MOTOR_PROTOCOL_MIN_RPM, min(MOTOR_PROTOCOL_MAX_RPM, speed_rpm))


def motor_settings_path() -> Path:
    if getattr(sys, "frozen", False):
        root = Path(os.environ.get("LOCALAPPDATA", Path.home())) / "AlgoMonitor"
        return root / "motor_control_config.json"
    return Path(__file__).with_name("motor_control_config.json")


def can_log_directory() -> Path:
    if getattr(sys, "frozen", False):
        root = Path(os.environ.get("LOCALAPPDATA", Path.home())) / "AlgoMonitor"
        return root / "can_logs"
    return Path(__file__).with_name("can_logs")


def automatic_test_directory() -> Path:
    if getattr(sys, "frozen", False):
        root = Path(os.environ.get("LOCALAPPDATA", Path.home())) / "AlgoMonitor"
        return root / "automatic_tests"
    return Path(__file__).with_name("automatic_tests")


class MotorControlWidget(QtWidgets.QGroupBox):
    """Owns the PCAN connection and all motor operations."""

    worker_status = Signal(str)
    worker_connected = Signal(bool)
    worker_finished = Signal(float)
    worker_position = Signal(int)
    auto_test_result = Signal(object)
    repeatability_log = Signal(str)

    def __init__(self, parent=None, sensor_sample_provider=None):
        super().__init__("电机压力控制", parent)
        self.setObjectName("MotorControl")
        self.setCheckable(True)
        self.setChecked(True)

        self.motor = None
        self._worker = None
        self._busy = False
        self._repeating = False
        self._closing = False
        self._sensor_sample_provider = sensor_sample_provider
        self._zero_position_counts = None
        self._maximum_position_counts = None
        self._maximum_press_angle_deg = None
        self._auto_test_kind = None
        self._stop_event = threading.Event()
        self._operation_lock = threading.Lock()
        self._settings_path = motor_settings_path()
        self._worker_started_at = None
        self._can_log_lock = threading.Lock()
        self._can_log_handle = None
        self._can_log_path = None
        self._can_log_open_error = None
        self._open_can_log()
        self._save_timer = QtCore.QTimer(self)
        self._save_timer.setSingleShot(True)
        self._save_timer.setInterval(400)
        self._save_timer.timeout.connect(self._save_settings)

        settings = self._load_settings()
        self._random_test_settings = {
            "rounds": max(1, int(settings["random_test_rounds"])),
            "min_angle_deg": max(1, int(settings["random_test_min_angle_deg"])),
            "max_angle_deg": max(1.0, float(settings["random_test_max_angle_deg"])),
            "hold_min_seconds": max(0.0, float(settings["random_test_hold_min_seconds"])),
            "hold_max_seconds": max(0.0, float(settings["random_test_hold_max_seconds"])),
            "release_observe_seconds": max(0.1, float(settings["random_test_release_observe_seconds"])),
        }
        if self._random_test_settings["hold_max_seconds"] < self._random_test_settings["hold_min_seconds"]:
            self._random_test_settings["hold_max_seconds"] = self._random_test_settings["hold_min_seconds"]
        self._auto_config_error = None
        try:
            self._auto_config = MotorAutoTestConfig.from_mapping(settings)
        except ValueError as exc:
            self._auto_config = MotorAutoTestConfig()
            self._auto_config_error = str(exc)
        self._build_ui(settings)
        self.toggled.connect(self._set_expanded)
        self.worker_status.connect(self._set_status)
        self.worker_connected.connect(self._set_connected)
        self.worker_finished.connect(self._on_worker_finished)
        self.worker_position.connect(self._set_position)
        self.auto_test_result.connect(self._on_auto_test_result)
        self.repeatability_log.connect(self._append_repeatability_log)
        self._set_expanded(True)
        self._refresh_controls()
        if self._auto_config_error is not None:
            self._set_status(
                f"自动测试参数无效，已使用默认值：{self._auto_config_error}"
            )
        if self._can_log_path is not None:
            self._record_can_event(f"LOG session started file={self._can_log_path}")
        elif self._can_log_open_error is not None:
            self._record_can_event(
                f"LOG file unavailable; UI logging only: {self._can_log_open_error!r}"
            )

    def _build_ui(self, settings):
        outer = QtWidgets.QVBoxLayout(self)
        outer.setContentsMargins(9, 12, 9, 8)
        outer.setSpacing(6)

        self.content = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(self.content)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(6)

        connection_row = QtWidgets.QHBoxLayout()
        self.can_status_label = QtWidgets.QLabel("CAN 未连接")
        self.can_status_label.setObjectName("MotorStatus")
        self.can_status_label.setMinimumWidth(0)
        self.can_status_label.setWordWrap(True)
        self.can_status_label.setToolTip("PCAN_USBBUS1 · 500 kbps · 电机节点 1")
        connection_row.addWidget(self.can_status_label, 1)
        self.connect_button = QtWidgets.QPushButton("连接 CAN")
        self.connect_button.setObjectName("MotorUtilityButton")
        self.connect_button.clicked.connect(self.toggle_connection)
        connection_row.addWidget(self.connect_button)
        layout.addLayout(connection_row)

        parameter_grid = QtWidgets.QGridLayout()
        parameter_grid.setHorizontalSpacing(6)
        parameter_grid.setVerticalSpacing(5)

        self.move_count_units_input = QtWidgets.QSpinBox()
        self.move_count_units_input.setRange(1, 100000)
        self.move_count_units_input.setSuffix(" ×4096 counts")
        self.move_count_units_input.setValue(int(settings["move_count_units"]))
        self.move_count_units_input.setToolTip("实际移动counts = 输入倍数 × 4096")
        parameter_grid.addWidget(QtWidgets.QLabel("移动档位"), 0, 0)
        parameter_grid.addWidget(self.move_count_units_input, 0, 1)

        self.speed_input = QtWidgets.QSpinBox()
        self.speed_input.setRange(
            rpm_to_counts_per_second(MOTOR_PROTOCOL_MIN_RPM),
            rpm_to_counts_per_second(MOTOR_PROTOCOL_MAX_RPM),
        )
        self.speed_input.setSingleStep(POSITION_COUNT_UNIT)
        self.speed_input.setSuffix(" counts/s")
        self.speed_input.setValue(int(settings["speed_counts_per_second"]))
        self.speed_input.setToolTip(
            "电机位置计数每秒；发送CAN命令时自动换算为驱动器协议要求的RPM"
        )
        parameter_grid.addWidget(QtWidgets.QLabel("速度"), 0, 2)
        parameter_grid.addWidget(self.speed_input, 0, 3)

        self.wait_input = QtWidgets.QDoubleSpinBox()
        self.wait_input.setRange(0.0, 3600.0)
        self.wait_input.setDecimals(2)
        self.wait_input.setSuffix(" s")
        self.wait_input.setValue(float(settings["wait_seconds"]))
        parameter_grid.addWidget(QtWidgets.QLabel("到位等待"), 1, 0)
        parameter_grid.addWidget(self.wait_input, 1, 1)

        self.repeat_input = QtWidgets.QSpinBox()
        self.repeat_input.setRange(1, 100000)
        self.repeat_input.setSuffix(" 次")
        self.repeat_input.setValue(int(settings["repeat_count"]))
        parameter_grid.addWidget(QtWidgets.QLabel("往复次数"), 1, 2)
        parameter_grid.addWidget(self.repeat_input, 1, 3)
        layout.addLayout(parameter_grid)

        option_row = QtWidgets.QHBoxLayout()
        self.position_label = QtWidgets.QLabel("位置 -- counts")
        self.position_label.setObjectName("MotorPosition")
        option_row.addWidget(self.position_label)
        self.press_first_checkbox = QtWidgets.QCheckBox("往复时先下压")
        self.press_first_checkbox.setChecked(bool(settings["press_first"]))
        option_row.addWidget(self.press_first_checkbox)
        option_row.addStretch(1)
        layout.addLayout(option_row)

        action_row = QtWidgets.QHBoxLayout()
        self.press_button = QtWidgets.QPushButton("下压")
        self.press_button.setObjectName("MotorPressButton")
        self.press_button.setToolTip("下压指定counts")
        self.press_button.clicked.connect(lambda: self.start_move(-1))
        self.lift_button = QtWidgets.QPushButton("抬升")
        self.lift_button.setObjectName("MotorLiftButton")
        self.lift_button.setToolTip("抬升指定counts")
        self.lift_button.clicked.connect(lambda: self.start_move(1))
        self.repeat_button = QtWidgets.QPushButton("开始往复")
        self.repeat_button.setObjectName("MotorRepeatButton")
        self.repeat_button.clicked.connect(self.start_repeat)
        self.stop_button = QtWidgets.QPushButton("停止")
        self.stop_button.setObjectName("MotorStopButton")
        self.stop_button.clicked.connect(self.request_stop)
        action_row.addWidget(self.press_button)
        action_row.addWidget(self.lift_button)
        action_row.addWidget(self.repeat_button)
        action_row.addWidget(self.stop_button)
        layout.addLayout(action_row)

        auto_test_row = QtWidgets.QHBoxLayout()
        self.find_zero_button = QtWidgets.QPushButton("寻找零点")
        self.find_zero_button.setObjectName("MotorZeroButton")
        zero_step_counts = round(
            self._auto_config.zero_step_deg
            / 360.0
            * PD42S1Motor.COUNTS_PER_TURN
        )
        self.find_zero_button.setToolTip(
            f"从当前位置开始，每次下压 {zero_step_counts} counts，"
            f"CH4～CH7 Signal 和连续大于 "
            f"{self._auto_config.contact_signal_threshold} 后记录逻辑零点"
        )
        self.find_zero_button.clicked.connect(self.start_find_zero)
        self.find_max_button = QtWidgets.QPushButton("寻找最大量程")
        self.find_max_button.setObjectName("MotorRangeButton")
        maximum_step_counts = round(
            self._auto_config.max_step_deg
            / 360.0
            * PD42S1Motor.COUNTS_PER_TURN
        )
        self.find_max_button.setToolTip(
            f"需要先寻找零点；每次下压 {maximum_step_counts} counts，"
            f"任一 CH4～CH7 Raw 达到 {self._auto_config.raw_limit} 后记录最大位置"
        )
        self.find_max_button.clicked.connect(self.start_find_max_range)
        auto_test_row.addWidget(self.find_zero_button)
        auto_test_row.addWidget(self.find_max_button)
        layout.addLayout(auto_test_row)

        random_test_row = QtWidgets.QHBoxLayout()
        self.start_random_test_button = QtWidgets.QPushButton("开始自动测试")
        self.start_random_test_button.setObjectName("MotorAutoButton")
        self.start_random_test_button.setToolTip(
            f"从零点开始随机下压 {int(settings['random_test_rounds'])} 次；"
            "位置范围使用counts记录"
        )
        self.start_random_test_button.clicked.connect(self.start_random_press_test)
        self.stop_random_test_button = QtWidgets.QPushButton("中途停止测试")
        self.stop_random_test_button.setObjectName("MotorStopButton")
        self.stop_random_test_button.clicked.connect(self.request_stop)
        random_test_row.addWidget(self.start_random_test_button)
        random_test_row.addWidget(self.stop_random_test_button)
        layout.addLayout(random_test_row)

        self.auto_test_result_label = QtWidgets.QLabel("自动测试：尚未寻找零点")
        self.auto_test_result_label.setObjectName("MotorAutoTestResult")
        self.auto_test_result_label.setWordWrap(True)
        self.auto_test_result_label.setToolTip(
            f"零点步进 {zero_step_counts} counts；"
            f"量程步进 {maximum_step_counts} counts；"
            f"Raw 上限 {self._auto_config.raw_limit}；"
            f"参数文件 {self._settings_path}"
        )
        layout.addWidget(self.auto_test_result_label)

        self.repeatability_group = QtWidgets.QGroupBox("重复精度测试")
        repeatability_layout = QtWidgets.QVBoxLayout(self.repeatability_group)
        repeatability_layout.setContentsMargins(8, 8, 8, 8)
        repeatability_layout.setSpacing(5)

        repeatability_button_row = QtWidgets.QHBoxLayout()
        repeatability_button_row.addWidget(QtWidgets.QLabel("测试档位"))
        self.repeatability_count_units_input = QtWidgets.QSpinBox()
        self.repeatability_count_units_input.setRange(1, 100000)
        self.repeatability_count_units_input.setSuffix(" ×4096 counts")
        self.repeatability_count_units_input.setValue(
            int(settings["repeatability_count_units"])
        )
        self.repeatability_count_units_input.setToolTip(
            "每轮下压和抬升counts = 输入倍数 × 4096"
        )
        repeatability_button_row.addWidget(self.repeatability_count_units_input)
        self.start_repeatability_button = QtWidgets.QPushButton("快速连续测试")
        self.start_repeatability_button.setObjectName("MotorRapidButton")
        self.start_repeatability_button.setToolTip(
            "按输入counts重复10次，抬升后只短暂等待即开始下一轮"
        )
        self.start_repeatability_button.clicked.connect(
            lambda: self.start_repeatability_test("rapid")
        )
        self.start_full_recovery_test_button = QtWidgets.QPushButton("完全恢复测试")
        self.start_full_recovery_test_button.setObjectName("MotorRecoveryButton")
        self.start_full_recovery_test_button.setToolTip(
            "按输入counts重复10次，每轮抬升后等待CH4～CH7全部进入IDLE并再稳定1秒"
        )
        self.start_full_recovery_test_button.clicked.connect(
            lambda: self.start_repeatability_test("full")
        )
        self.stop_repeatability_button = QtWidgets.QPushButton("停止测试")
        self.stop_repeatability_button.setObjectName("MotorStopButton")
        self.stop_repeatability_button.clicked.connect(self.request_stop)
        repeatability_button_row.addWidget(self.start_repeatability_button)
        repeatability_button_row.addWidget(self.start_full_recovery_test_button)
        repeatability_button_row.addWidget(self.stop_repeatability_button)
        repeatability_layout.addLayout(repeatability_button_row)

        self.repeatability_log_view = QtWidgets.QPlainTextEdit()
        self.repeatability_log_view.setObjectName("RepeatabilityLog")
        self.repeatability_log_view.setReadOnly(True)
        self.repeatability_log_view.setMaximumBlockCount(500)
        self.repeatability_log_view.setMinimumHeight(125)
        self.repeatability_log_view.setSizePolicy(
            QtWidgets.QSizePolicy.Policy.Expanding,
            QtWidgets.QSizePolicy.Policy.Expanding,
        )
        self.repeatability_log_view.setPlaceholderText(
            "测试日志将在这里显示每次CH4～CH7的Signal值、总和及最终极差。"
        )
        repeatability_layout.addWidget(self.repeatability_log_view, 1)
        layout.addWidget(self.repeatability_group, 1)

        outer.addWidget(self.content)
        self.setSizePolicy(
            QtWidgets.QSizePolicy.Policy.Preferred,
            QtWidgets.QSizePolicy.Policy.Expanding,
        )
        self.setStyleSheet("""
            QGroupBox#MotorControl {
                border: 1px solid #35506b;
                border-radius: 7px;
                margin-top: 7px;
                padding-top: 5px;
                font-weight: 700;
                background: #0b1119;
            }
            QGroupBox#MotorControl::title {
                subcontrol-origin: margin;
                left: 10px;
                padding: 0 5px;
                color: #91dff9;
            }
            QLabel#MotorStatus { color: #aab8c8; font-weight: 600; }
            QLabel#MotorPosition {
                color: #57d5ff;
                font-family: Consolas, "Microsoft YaHei";
                font-size: 18px;
                font-weight: 700;
            }
            QLabel#MotorAutoTestResult { color: #f4d35e; font-weight: 600; }
            QPlainTextEdit#RepeatabilityLog {
                background: #070b10;
                color: #b9e6ff;
                border: 1px solid #31475d;
                font-family: Consolas, "Microsoft YaHei";
                font-size: 14px;
            }
            QGroupBox#MotorControl QPushButton {
                min-height: 28px;
                border: 1px solid #9eacb8;
                border-radius: 5px;
                padding: 2px 12px;
                color: #17212b;
                font-weight: 700;
            }
            QPushButton#MotorUtilityButton { background: #d8e1eb; }
            QPushButton#MotorUtilityButton:hover { background: #e7edf3; }
            QPushButton#MotorPressButton { background: #efc8b7; border-color: #c89b88; }
            QPushButton#MotorPressButton:hover { background: #f6d8ca; }
            QPushButton#MotorLiftButton { background: #bfdcd3; border-color: #8fb8ac; }
            QPushButton#MotorLiftButton:hover { background: #d2e9e2; }
            QPushButton#MotorRepeatButton { background: #c9d6e9; border-color: #98aac5; }
            QPushButton#MotorRepeatButton:hover { background: #dce5f2; }
            QPushButton#MotorZeroButton { background: #ead9ac; border-color: #c5ae71; }
            QPushButton#MotorZeroButton:hover { background: #f3e7c7; }
            QPushButton#MotorRangeButton { background: #d6c7e5; border-color: #aa94c0; }
            QPushButton#MotorRangeButton:hover { background: #e5dcef; }
            QPushButton#MotorAutoButton { background: #c3dec0; border-color: #91b58d; }
            QPushButton#MotorAutoButton:hover { background: #d7ead4; }
            QPushButton#MotorRapidButton { background: #bddce6; border-color: #8ab4c2; }
            QPushButton#MotorRapidButton:hover { background: #d3eaf1; }
            QPushButton#MotorRecoveryButton { background: #d0cae7; border-color: #a29ac2; }
            QPushButton#MotorRecoveryButton:hover { background: #e1ddef; }
            QPushButton#MotorStopButton { background: #edbbb6; border-color: #c68780; }
            QPushButton#MotorStopButton:hover { background: #f5cfcb; }
            QGroupBox#MotorControl QPushButton:pressed {
                border-color: #62717f;
                color: #0d151c;
            }
            QGroupBox#MotorControl QPushButton:disabled {
                background: #59636d;
                border-color: #69747f;
                color: #aab2ba;
            }
        """)

        for widget in (
            self.move_count_units_input,
            self.speed_input,
            self.wait_input,
            self.repeat_input,
            self.press_first_checkbox,
            self.repeatability_count_units_input,
        ):
            if hasattr(widget, "valueChanged"):
                widget.valueChanged.connect(self._schedule_save)
            else:
                widget.stateChanged.connect(self._schedule_save)

    def _open_can_log(self):
        try:
            log_directory = can_log_directory()
            log_directory.mkdir(parents=True, exist_ok=True)
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
            self._can_log_path = log_directory / f"can_log_{timestamp}.log"
            self._can_log_handle = self._can_log_path.open(
                "a", encoding="utf-8", buffering=1
            )
        except OSError as exc:
            self._can_log_handle = None
            self._can_log_path = None
            self._can_log_open_error = exc

    def _record_can_event(self, message):
        timestamp = datetime.now().astimezone().isoformat(timespec="milliseconds")
        thread_name = threading.current_thread().name
        line = f"[{timestamp}] [{thread_name}] {message}"
        with self._can_log_lock:
            if self._can_log_handle is not None:
                try:
                    self._can_log_handle.write(line + "\n")
                except (OSError, ValueError):
                    self._can_log_handle = None

    def _load_settings(self):
        settings = dict(DEFAULT_SETTINGS)
        try:
            if self._settings_path.exists():
                loaded = json.loads(self._settings_path.read_text(encoding="utf-8"))
                for key in settings:
                    if key in loaded:
                        settings[key] = loaded[key]
                if "speed_counts_per_second" not in loaded and "speed" in loaded:
                    settings["speed_counts_per_second"] = rpm_to_counts_per_second(
                        int(loaded["speed"])
                    )
        except (OSError, ValueError, TypeError):
            pass
        return settings

    @Slot()
    def _schedule_save(self, *_args):
        self._save_timer.start()

    @Slot()
    def _save_settings(self):
        settings = {
            "move_count_units": self.move_count_units_input.value(),
            "speed_counts_per_second": self.speed_input.value(),
            "wait_seconds": self.wait_input.value(),
            "repeat_count": self.repeat_input.value(),
            "press_first": self.press_first_checkbox.isChecked(),
            "auto_zero_step_deg": self._auto_config.zero_step_deg,
            "auto_max_step_deg": self._auto_config.max_step_deg,
            "auto_contact_signal_threshold": self._auto_config.contact_signal_threshold,
            "auto_raw_limit": self._auto_config.raw_limit,
            "auto_ready_lift_deg": self._auto_config.ready_lift_deg,
            "auto_sensor_settle_seconds": self._auto_config.sensor_settle_seconds,
            "auto_sensor_frame_timeout_seconds": self._auto_config.sensor_frame_timeout_seconds,
            "auto_motor_position_timeout_seconds": self._auto_config.motor_position_timeout_seconds,
            "auto_max_search_travel_deg": self._auto_config.max_search_travel_deg,
            "auto_confirmation_frames": self._auto_config.confirmation_frames,
            "random_test_rounds": self._random_test_settings["rounds"],
            "random_test_min_angle_deg": self._random_test_settings["min_angle_deg"],
            "random_test_max_angle_deg": self._random_test_settings["max_angle_deg"],
            "random_test_hold_min_seconds": self._random_test_settings["hold_min_seconds"],
            "random_test_hold_max_seconds": self._random_test_settings["hold_max_seconds"],
            "random_test_release_observe_seconds": self._random_test_settings["release_observe_seconds"],
            "repeatability_count_units": self.repeatability_count_units_input.value(),
        }
        try:
            self._settings_path.parent.mkdir(parents=True, exist_ok=True)
            temporary_path = self._settings_path.with_suffix(".json.tmp")
            temporary_path.write_text(
                json.dumps(settings, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
            temporary_path.replace(self._settings_path)
        except OSError as exc:
            self._set_status(f"参数保存失败: {exc}")

    @Slot(bool)
    def _set_expanded(self, expanded):
        self.content.setVisible(expanded)
        self.setMaximumHeight(self.content.maximumHeight() if expanded else 30)
        self.setMinimumHeight(0 if not expanded else 225)

    @Slot()
    def toggle_connection(self):
        if self._busy:
            self._record_can_event("UI connect/disconnect ignored: motor worker is busy")
            return
        if self.motor is None:
            self.connect_can()
        else:
            self._record_can_event("UI disconnect requested")
            self._start_worker(self._disconnect_motor, "正在断开 CAN...")

    @Slot()
    def connect_can(self):
        if self._closing:
            self._record_can_event("CAN connect ignored: application is closing")
            return
        if self.motor is not None:
            self._record_can_event("CAN connect skipped: already connected")
            return
        if self._busy:
            self._record_can_event("CAN connect ignored: motor worker is busy")
            return
        self._record_can_event("CAN connect requested")
        self._start_worker(self._connect_motor, "正在连接 CAN...")

    def _connect_motor(self):
        motor = PD42S1Motor(PD42S1Config(), event_logger=self._record_can_event)
        try:
            motor.open()
            motor.enable_motor()
        except Exception:
            motor.close()
            raise
        self.motor = motor
        self.worker_connected.emit(True)
        self.worker_status.emit("CAN 已连接 · 电机已使能")

    def _disconnect_motor(self):
        self._stop_event.set()
        motor = self.motor
        self.motor = None
        if motor is not None:
            motor.close()
        self.worker_connected.emit(False)
        self.worker_status.emit("CAN 未连接")

    @Slot()
    def start_move(self, direction):
        action = "下压" if direction < 0 else "抬升"
        if self.motor is None:
            self._record_can_event(f"UI {action} ignored: CAN is not connected")
            return
        if self._busy:
            self._record_can_event(f"UI {action} ignored: motor worker is busy")
            return
        move_counts = self.move_count_units_input.value() * POSITION_COUNT_UNIT
        signed_counts = move_counts * direction
        speed_counts_per_second = self.speed_input.value()
        speed_rpm = counts_per_second_to_rpm(speed_counts_per_second)
        self._record_can_event(
            f"UI {action} accepted counts={move_counts} "
            f"speed={speed_counts_per_second} counts/s protocol_speed={speed_rpm} RPM"
        )

        def task():
            self.motor.move_relative_counts(
                signed_counts,
                speed_rpm=speed_rpm,
                accel=100,
            )
            self.worker_status.emit(
                f"{action}命令已发送: {move_counts} counts · "
                f"{speed_counts_per_second} counts/s"
            )

        self._start_worker(task, f"正在{action}...")

    @Slot()
    def start_repeat(self):
        if self.motor is None:
            self._record_can_event("UI repeat ignored: CAN is not connected")
            return
        if self._busy:
            self._record_can_event("UI repeat ignored: motor worker is busy")
            return

        move_counts = self.move_count_units_input.value() * POSITION_COUNT_UNIT
        speed_counts_per_second = self.speed_input.value()
        speed_rpm = counts_per_second_to_rpm(speed_counts_per_second)
        wait_seconds = self.wait_input.value()
        repeat_count = self.repeat_input.value()
        directions = (-1, 1) if self.press_first_checkbox.isChecked() else (1, -1)
        self._stop_event.clear()
        self._repeating = True
        self._record_can_event(
            f"UI repeat accepted counts={move_counts} "
            f"speed={speed_counts_per_second} counts/s protocol_speed={speed_rpm} RPM "
            f"wait={wait_seconds:g} s count={repeat_count}"
        )

        def task():
            try:
                for cycle in range(1, repeat_count + 1):
                    for direction in directions:
                        if self._stop_event.is_set():
                            self._brake_after_stop()
                            return
                        action = "下压" if direction < 0 else "抬升"
                        self.worker_status.emit(f"往复 {cycle}/{repeat_count}: 正在{action}")
                        start_counts = self.motor.read_position_counts()
                        target_counts = start_counts + direction * move_counts
                        self.motor.move_relative_counts(
                            direction * move_counts,
                            speed_rpm=speed_rpm,
                            accel=100,
                        )
                        if not self._wait_until_position(start_counts, target_counts):
                            self._brake_after_stop()
                            return
                        if self._stop_event.wait(wait_seconds):
                            self._brake_after_stop()
                            return
                self.worker_status.emit(f"往复完成: {repeat_count} 次")
            finally:
                self._repeating = False

        self._start_worker(task, "往复运动已开始")

    @Slot()
    def start_find_zero(self):
        if not self._validate_auto_test_start("寻找零点", require_raw=False):
            return
        self._stop_event.clear()
        self._auto_test_kind = "zero"
        tester = self._make_auto_tester()
        self._record_can_event(
            f"AUTO zero start step={self._auto_config.zero_step_deg:g} deg "
            f"signal_threshold={self._auto_config.contact_signal_threshold}"
        )

        def task():
            try:
                result = tester.find_zero()
                result["ok"] = True
            except MotorAutoTestCancelled as exc:
                self._brake_after_stop()
                result = {"kind": "zero", "ok": False, "cancelled": True, "error": str(exc)}
            except Exception as exc:
                recovery_error = tester.recover_to_safe_position()
                error_text = str(exc)
                if recovery_error is not None:
                    error_text += f"；返回起始位置失败：{recovery_error}"
                result = {"kind": "zero", "ok": False, "error": error_text}
                self._record_can_event(f"AUTO zero failed: {exc!r}")
            self.auto_test_result.emit(result)

        self._start_worker(task, "自动寻找零点已开始")

    @Slot()
    def start_find_max_range(self):
        if self._zero_position_counts is None:
            self._set_status("请先完成寻找零点，再寻找最大量程")
            return
        if not self._validate_auto_test_start("寻找最大量程", require_raw=True):
            return
        self._stop_event.clear()
        self._auto_test_kind = "max_range"
        zero_position_counts = self._zero_position_counts
        tester = self._make_auto_tester()
        self._record_can_event(
            f"AUTO max-range start step={self._auto_config.max_step_deg:g} deg "
            f"raw_limit={self._auto_config.raw_limit} zero_counts={zero_position_counts}"
        )

        def task():
            try:
                result = tester.find_max_range(zero_position_counts)
                result["ok"] = True
            except MotorAutoTestCancelled as exc:
                self._brake_after_stop()
                result = {
                    "kind": "max_range",
                    "ok": False,
                    "cancelled": True,
                    "error": str(exc),
                }
            except Exception as exc:
                recovery_error = tester.recover_to_safe_position()
                error_text = str(exc)
                if recovery_error is not None:
                    error_text += f"；返回准备位失败：{recovery_error}"
                result = {"kind": "max_range", "ok": False, "error": error_text}
                self._record_can_event(f"AUTO max-range failed: {exc!r}")
            self.auto_test_result.emit(result)

        self._start_worker(task, "自动寻找最大量程已开始")

    @Slot()
    def start_random_press_test(self):
        if self._zero_position_counts is None or self._maximum_press_angle_deg is None:
            self._set_status("请先完成寻找零点和寻找最大量程，再开始随机自动测试")
            return
        if not self._validate_auto_test_start("随机自动测试", require_raw=True):
            return

        maximum_angle_deg = min(
            self._maximum_press_angle_deg,
            self._random_test_settings["max_angle_deg"],
        )
        if maximum_angle_deg < self._random_test_settings["min_angle_deg"]:
            self._set_status("可用最大量程小于随机测试最小角度，无法开始")
            return

        self._stop_event.clear()
        self._auto_test_kind = "random_press"
        tester = self._make_auto_tester()
        runner = RandomPressTestRunner(
            tester=tester,
            zero_position_counts=self._zero_position_counts,
            maximum_angle_deg=maximum_angle_deg,
            output_dir=automatic_test_directory(),
            rounds=self._random_test_settings["rounds"],
            minimum_angle_deg=self._random_test_settings["min_angle_deg"],
            hold_min_seconds=self._random_test_settings["hold_min_seconds"],
            hold_max_seconds=self._random_test_settings["hold_max_seconds"],
            release_observe_seconds=self._random_test_settings["release_observe_seconds"],
        )
        self._record_can_event(
            f"AUTO random-press start rounds={self._random_test_settings['rounds']} "
            f"angle={self._random_test_settings['min_angle_deg']}..{maximum_angle_deg:g} deg "
            f"hold={self._random_test_settings['hold_min_seconds']:g}.."
            f"{self._random_test_settings['hold_max_seconds']:g} s seed={runner.random_seed}"
        )

        def task():
            try:
                result = runner.run()
                result["ok"] = True
            except MotorAutoTestCancelled as exc:
                self._brake_after_stop()
                result = {
                    "kind": "random_press",
                    "ok": False,
                    "cancelled": True,
                    "error": str(exc),
                }
            except Exception as exc:
                recovery_error = tester.recover_to_safe_position()
                error_text = str(exc)
                if recovery_error is not None:
                    error_text += f"；返回零点失败：{recovery_error}"
                result = {"kind": "random_press", "ok": False, "error": error_text}
                self._record_can_event(f"AUTO random-press failed: {exc!r}")
            self.auto_test_result.emit(result)

        self._start_worker(task, "随机自动测试已开始")

    def start_repeatability_test(self, recovery_mode="rapid"):
        if not self._validate_auto_test_start("重复精度测试", require_raw=True):
            return

        self._stop_event.clear()
        self._auto_test_kind = "repeatability"
        press_count_units = self.repeatability_count_units_input.value()
        press_counts = press_count_units * POSITION_COUNT_UNIT
        mode_name = "快速连续" if recovery_mode == "rapid" else "完全恢复"
        self.repeatability_log_view.clear()
        self.repeatability_log.emit(
            f"准备获取10次固定{press_counts} counts有效重复精度结果，"
            f"档位={press_count_units}×4096，模式={mode_name}。"
        )
        if recovery_mode == "rapid":
            self.repeatability_log.emit(
                "快速连续模式允许预压停点在目标±20 counts内逐步收敛；"
                "最近3次实际下压停点完全相同后锁定为正式参考。"
            )
            self.repeatability_log.emit(
                "正式测试前最多预压10轮；最近3个有效预压Signal和的"
                "相对极差不超过0.5%后，开始采集10次正式结果。"
            )
        tester = self._make_auto_tester(
            progress_callback=self._emit_repeatability_progress,
        )
        runner = RepeatabilityTestRunner(
            tester=tester,
            output_dir=automatic_test_directory(),
            rounds=10,
            press_counts=press_counts,
            recovery_mode=recovery_mode,
        )
        self._record_can_event(
            f"AUTO repeatability start rounds=10 counts={press_counts} "
            f"recovery_mode={recovery_mode}"
        )

        def task():
            try:
                result = runner.run()
                result["ok"] = True
            except MotorAutoTestCancelled as exc:
                self._brake_after_stop()
                result = {
                    "kind": "repeatability",
                    "ok": False,
                    "cancelled": True,
                    "error": str(exc),
                }
            except Exception as exc:
                recovery_error = tester.recover_to_safe_position()
                error_text = str(exc)
                if recovery_error is not None:
                    error_text += f"；返回测试起点失败：{recovery_error}"
                result = {
                    "kind": "repeatability",
                    "ok": False,
                    "error": error_text,
                }
                self._record_can_event(f"AUTO repeatability failed: {exc!r}")
            self.auto_test_result.emit(result)

        self._start_worker(task, "重复精度测试已开始")

    def _validate_auto_test_start(self, action, require_raw):
        if self.motor is None:
            self._set_status(f"{action}失败：CAN 未连接")
            return False
        if self._busy:
            self._set_status(f"{action}失败：电机正在执行其他操作")
            return False
        if self._sensor_sample_provider is None:
            self._set_status(f"{action}失败：没有传感器数据源")
            return False
        sample = self._sensor_sample_provider()
        if sample is None:
            self._set_status(f"{action}失败：尚未收到传感器数据")
            return False
        if sample.get("channel_count", 0) < 8:
            self._set_status(f"{action}失败：当前数据不足 8 个通道")
            return False
        if sample.get("age_seconds", float("inf")) > self._auto_config.sensor_frame_timeout_seconds:
            self._set_status(f"{action}失败：传感器数据已经停止更新")
            return False
        if require_raw and not sample.get("has_raw", False):
            self._set_status(f"{action}失败：请先切换到 Debug 输出模式")
            return False
        return True

    def _make_auto_tester(self, progress_callback=None):
        return MotorAutoTester(
            motor=self.motor,
            sensor_sample_provider=self._sensor_sample_provider,
            stop_event=self._stop_event,
            config=self._auto_config,
            speed_rpm=counts_per_second_to_rpm(self.speed_input.value()),
            progress_callback=progress_callback or self._emit_auto_test_progress,
            position_callback=self.worker_position.emit,
        )

    def _emit_auto_test_progress(self, message):
        self._record_can_event(f"AUTO progress: {message}")
        self.worker_status.emit(message)

    def _emit_repeatability_progress(self, message):
        self._record_can_event(f"AUTO repeatability progress: {message}")
        self.worker_status.emit(message)
        self.repeatability_log.emit(message)

    @Slot(str)
    def _append_repeatability_log(self, message):
        timestamp = datetime.now().strftime("%H:%M:%S")
        self.repeatability_log_view.appendPlainText(f"[{timestamp}] {message}")
        scroll_bar = self.repeatability_log_view.verticalScrollBar()
        scroll_bar.setValue(scroll_bar.maximum())

    def _wait_until_position(self, start_counts, target_counts):
        move_counts = abs(target_counts - start_counts)
        minimum_movement = max(10, round(move_counts * 0.1))
        last_counts = None
        stable_samples = 0

        while not self._stop_event.is_set():
            current_counts = self.motor.read_position_counts()
            self.worker_position.emit(current_counts)
            moved = abs(current_counts - start_counts) >= minimum_movement
            if moved and last_counts is not None and abs(current_counts - last_counts) <= 10:
                stable_samples += 1
            else:
                stable_samples = 0
            if stable_samples >= 5:
                return True
            last_counts = current_counts
            self._stop_event.wait(0.1)
        return False

    def _brake_after_stop(self):
        if self.motor is not None:
            self.worker_status.emit("正在停止电机...")
            self.motor.brake_stop(auto_clear=True)
        self.worker_status.emit("电机已停止")

    @Slot()
    def request_stop(self):
        if self.motor is None:
            self._record_can_event("UI stop ignored: CAN is not connected")
            return
        self._record_can_event(f"UI stop requested busy={self._busy}")
        self._stop_event.set()
        if self._busy:
            self._set_status("已请求停止，等待当前 CAN 应答...")
            self._record_can_event(
                "UI stop deferred: current synchronous CAN request must finish first"
            )
            return
        self._start_worker(self._brake_after_stop, "正在停止电机...")

    def _start_worker(self, task, initial_status):
        if self._busy or self._closing:
            self._record_can_event(
                f"WORKER start ignored busy={self._busy} closing={self._closing}"
            )
            return
        self._busy = True
        self._worker_started_at = time.perf_counter()
        self._record_can_event(f"WORKER start status={initial_status}")
        self._set_status(initial_status)
        self._refresh_controls()
        self._record_can_event(
            "GUI motor controls locked until the current worker finishes"
        )

        def worker():
            try:
                with self._operation_lock:
                    task()
            except Exception as exc:
                self._record_can_event(
                    f"WORKER error: {exc!r}\n{traceback.format_exc().rstrip()}"
                )
                self.worker_status.emit(f"电机操作失败: {exc}")
                if self.motor is None:
                    self.worker_connected.emit(False)
            finally:
                finished_at = time.perf_counter()
                elapsed_ms = (finished_at - self._worker_started_at) * 1000.0
                self._record_can_event(
                    f"WORKER background finished elapsed={elapsed_ms:.3f} ms"
                )
                self.worker_finished.emit(finished_at)

        self._worker = threading.Thread(target=worker, name="motor-control", daemon=True)
        self._worker.start()

    @Slot(str)
    def _set_status(self, message):
        self.can_status_label.setText(message)
        self.can_status_label.setToolTip(message)

    @Slot(bool)
    def _set_connected(self, connected):
        self.connect_button.setText("断开 CAN" if connected else "连接 CAN")
        if not connected:
            self._zero_position_counts = None
            self._maximum_position_counts = None
            self._maximum_press_angle_deg = None
            self.auto_test_result_label.setText("自动测试：尚未寻找零点")
        self._refresh_controls()

    @Slot(int)
    def _set_position(self, counts):
        self.position_label.setText(f"位置 {int(counts)} counts")

    @Slot(float)
    def _on_worker_finished(self, emitted_at):
        queue_delay_ms = (time.perf_counter() - emitted_at) * 1000.0
        total_elapsed_ms = (
            (time.perf_counter() - self._worker_started_at) * 1000.0
            if self._worker_started_at is not None
            else 0.0
        )
        self._busy = False
        self._worker = None
        self._worker_started_at = None
        self._refresh_controls()
        self._record_can_event(
            f"GUI worker finished processed total={total_elapsed_ms:.3f} ms "
            f"queue_delay={queue_delay_ms:.3f} ms; controls refreshed"
        )

    @Slot(object)
    def _on_auto_test_result(self, result):
        self._auto_test_kind = None
        if not result.get("ok", False):
            prefix = "自动测试已停止" if result.get("cancelled", False) else "自动测试失败"
            message = f"{prefix}：{result.get('error', '未知错误')}"
            if result.get("kind") == "repeatability":
                self.repeatability_log.emit(message)
            self.auto_test_result_label.setText(message)
            self._set_status(message)
            self._refresh_controls()
            return

        if result["kind"] == "zero":
            self._zero_position_counts = int(result["zero_position_counts"])
            self._maximum_position_counts = None
            self._maximum_press_angle_deg = None
            message = (
                f"零点已找到：{self._zero_position_counts} counts；"
                f"准备位置={int(result['ready_position_counts'])} counts"
            )
            self._record_can_event(
                f"AUTO zero success counts={self._zero_position_counts} "
                f"signal_sum={result['signal_sum']} steps={result['steps']}"
            )
        elif result["kind"] == "max_range":
            self._maximum_position_counts = int(result["maximum_position_counts"])
            self._maximum_press_angle_deg = float(result["maximum_press_angle_deg"])
            trigger_text = ", ".join(f"CH{channel}" for channel in result["trigger_channels"])
            message = (
                f"最大量程已找到：相对零点下压 "
                f"{self._zero_position_counts - self._maximum_position_counts} counts；"
                f"触发通道 {trigger_text}；已返回准备位"
            )
            self._record_can_event(
                f"AUTO max-range success counts={self._maximum_position_counts} "
                f"press_deg={self._maximum_press_angle_deg:.3f} "
                f"raw={result['raw_values']} steps={result['steps']}"
            )
        elif result["kind"] == "repeatability":
            sums_text = ", ".join(str(value) for value in result["signal_sums"])
            message = (
                f"重复精度测试完成：模式={result['recovery_mode_name']}，"
                f"有效结果={result['rounds']}次，尝试={result['attempts']}次，"
                f"丢弃={result['rejected_attempts']}次；"
                f"平均值={result['average']:.2f}，最小={result['minimum']}，"
                f"最大={result['maximum']}，极差={result['span']}，"
                f"相对极差={result['relative_span_percent']:.3f}%"
            )
            if result["recovery_mode"] == "rapid":
                self.repeatability_log.emit(
                    f"预压：执行{result['precondition_rounds']}轮，"
                    f"有效{result['precondition_valid_rounds']}轮，"
                    f"可达下压参考={result['pressed_reference_counts']} counts，"
                    f"稳定窗口相对极差="
                    f"{result['precondition_relative_span_percent']:.3f}%，"
                    f"Signal和={result['precondition_signal_sums']}"
                )
            self.repeatability_log.emit(f"10次Signal和：{sums_text}")
            self.repeatability_log.emit(message)
            self.repeatability_log.emit(f"CSV：{result['result_path']}")
            self._record_can_event(
                f"AUTO repeatability success rounds={result['rounds']} "
                f"attempts={result['attempts']} rejected={result['rejected_attempts']} "
                f"precondition_rounds={result['precondition_rounds']} "
                f"precondition_relative_span="
                f"{result['precondition_relative_span_percent']:.6f}% "
                f"recovery_mode={result['recovery_mode']} "
                f"average={result['average']:.6f} min={result['minimum']} "
                f"max={result['maximum']} span={result['span']} "
                f"relative_span={result['relative_span_percent']:.6f}% "
                f"csv={result['result_path']}"
            )
        else:
            message = (
                f"随机自动测试完成：{result['rounds']} 轮；"
                f"状态异常 {result['state_failures']} 轮；"
                f"SLOW_BACK Signal 非零 {result['slow_back_failures']} 轮；"
                f"汇总文件 {result['summary_path']}"
            )
            self._record_can_event(
                f"AUTO random-press success rounds={result['rounds']} "
                f"state_failures={result['state_failures']} "
                f"slow_back_failures={result['slow_back_failures']} "
                f"seed={result['random_seed']} detail={result['detail_path']} "
                f"summary={result['summary_path']}"
            )
        self.auto_test_result_label.setText(message)
        self._set_status(message)
        self._refresh_controls()

    def _refresh_controls(self):
        connected = self.motor is not None
        self.connect_button.setEnabled(not self._busy)
        self.press_button.setEnabled(connected and not self._busy)
        self.lift_button.setEnabled(connected and not self._busy)
        self.repeat_button.setEnabled(connected and not self._busy)
        self.find_zero_button.setEnabled(connected and not self._busy)
        self.find_max_button.setEnabled(
            connected and not self._busy and self._zero_position_counts is not None
        )
        self.start_random_test_button.setEnabled(
            connected
            and not self._busy
            and self._zero_position_counts is not None
            and self._maximum_press_angle_deg is not None
        )
        self.stop_random_test_button.setEnabled(
            connected and self._busy and self._auto_test_kind == "random_press"
        )
        self.start_repeatability_button.setEnabled(connected and not self._busy)
        self.start_full_recovery_test_button.setEnabled(connected and not self._busy)
        self.repeatability_count_units_input.setEnabled(not self._busy)
        self.stop_repeatability_button.setEnabled(
            connected and self._busy and self._auto_test_kind == "repeatability"
        )
        self.stop_button.setEnabled(connected)
        for widget in (
            self.move_count_units_input,
            self.speed_input,
            self.wait_input,
            self.repeat_input,
            self.press_first_checkbox,
        ):
            widget.setEnabled(not self._busy)

    def shutdown(self):
        self._record_can_event("SHUTDOWN begin")
        self._closing = True
        self._stop_event.set()
        self._save_timer.stop()
        self._save_settings()
        worker = self._worker
        if worker is not None and worker.is_alive():
            worker.join(timeout=1.2)
        worker_alive = worker is not None and worker.is_alive()
        if worker_alive:
            self._record_can_event("SHUTDOWN worker still active after 1200 ms")
        motor = self.motor
        self.motor = None
        if motor is not None and not worker_alive:
            try:
                motor.close()
            except Exception as exc:
                self._record_can_event(f"SHUTDOWN close error: {exc!r}")
        self._record_can_event("SHUTDOWN end")
        if not worker_alive:
            with self._can_log_lock:
                if self._can_log_handle is not None:
                    try:
                        self._can_log_handle.close()
                    except OSError:
                        pass
                    self._can_log_handle = None
