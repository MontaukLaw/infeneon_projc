import struct
import threading
import time

from config import (
    BAUD_RATE,
    COMMAND_TYPE_RECALIBRATE,
    COMMAND_TYPE_GET_CAPSENSE_NSUB_TIER,
    COMMAND_TYPE_SET_CAPSENSE_NSUB_TIER,
    COMMAND_TYPE_SET_OUTPUT_MODE,
    DEVICE_TYPE,
    FRAME_MAGIC,
    FRAME_VERSION,
)
from frame_parser import AlgoFrameParser
from qt_compat import QtCore, Signal


class SerialReaderThread(QtCore.QThread):
    state_changed = Signal(bool, str)
    stream_started = Signal()
    command_ack = Signal(int)
    nsub_status = Signal(object)

    def __init__(self, port_name, data_buffer, baud_rate=BAUD_RATE, parent=None, data_recorder=None):
        super().__init__(parent)
        self.port_name = port_name
        self.data_buffer = data_buffer
        self.baud_rate = baud_rate
        self._running = False
        self._serial = None
        self._write_lock = threading.Lock()
        self.data_recorder = data_recorder

    def stop(self):
        self._running = False
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass

    def send_command(self, command):
        with self._write_lock:
            if self._serial is None or not self._serial.is_open:
                return False
            try:
                self._serial.write(command)
                self._serial.flush()
                return True
            except Exception:
                return False

    def send_output_mode(self, output_mode):
        command = struct.pack(
            "<4sBBBBHB",
            FRAME_MAGIC,
            FRAME_VERSION,
            COMMAND_TYPE_SET_OUTPUT_MODE,
            DEVICE_TYPE,
            0,
            1,
            output_mode,
        )
        return self.send_command(command + command)

    def send_recalibration(self):
        return self.send_command(
            struct.pack(
                "<4sBBBBH",
                FRAME_MAGIC,
                FRAME_VERSION,
                COMMAND_TYPE_RECALIBRATE,
                DEVICE_TYPE,
                0,
                0,
            )
        )

    def set_nsub_tier(self, nsub):
        command = struct.pack(
            "<4sBBBBHH",
            FRAME_MAGIC,
            FRAME_VERSION,
            COMMAND_TYPE_SET_CAPSENSE_NSUB_TIER,
            DEVICE_TYPE,
            0,
            2,
            int(nsub),
        )
        return self.send_command(command)

    def get_nsub_tier_status(self):
        command = struct.pack(
            "<4sBBBBH",
            FRAME_MAGIC,
            FRAME_VERSION,
            COMMAND_TYPE_GET_CAPSENSE_NSUB_TIER,
            DEVICE_TYPE,
            0,
            0,
        )
        return self.send_command(command)

    def run(self):
        try:
            import serial
        except ImportError:
            self.state_changed.emit(False, "pyserial is not installed")
            return

        parser = AlgoFrameParser()
        self._running = True
        stream_started = False

        try:
            self._serial = serial.Serial(self.port_name, self.baud_rate, timeout=0.02)
            self.state_changed.emit(True, "Connected: " + self.port_name)

            while self._running:
                waiting = self._serial.in_waiting
                data = self._serial.read(waiting if waiting else 1)
                if not data:
                    time.sleep(0.001)
                    continue

                for frame in parser.feed(data):
                    if self.data_recorder is not None:
                        self.data_recorder.record(frame)
                    if frame["type"] == "command_ack":
                        self.command_ack.emit(frame["result"])
                    elif frame["type"] == "capsense_nsub_tier_status":
                        self.nsub_status.emit(frame)
                    else:
                        if not stream_started:
                            stream_started = True
                            self.stream_started.emit()
                        self.data_buffer.append_frame(frame)

        except Exception as exc:
            if self._running:
                self.state_changed.emit(False, str(exc))
        finally:
            if self._serial is not None:
                try:
                    self._serial.close()
                except Exception:
                    pass
                self._serial = None
            self._running = False
            self.state_changed.emit(False, "Disconnected")
