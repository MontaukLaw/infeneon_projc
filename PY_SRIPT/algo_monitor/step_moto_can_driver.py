"""PD42S1 stepper motor CAN driver used by the integrated monitor UI."""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Optional

try:
    import can
except ModuleNotFoundError:
    can = None


class PD42S1Error(Exception):
    """PD42S1 base exception."""


class PD42S1TimeoutError(PD42S1Error):
    """Raised when no complete response is received before the timeout."""


class PD42S1ProtocolError(PD42S1Error):
    """Raised when a private-protocol packet is malformed."""


class PD42S1DeviceError(PD42S1Error):
    """Raised when the motor controller explicitly rejects a command."""

    def __init__(self, function_code: int, result_code: int, response: bytes):
        self.function_code = int(function_code)
        self.result_code = int(result_code)
        self.response = bytes(response)
        super().__init__(
            f"电机返回错误 0x{self.result_code:02X}: {self.response.hex(' ')}"
        )


@dataclass(frozen=True)
class PD42S1Config:
    interface: str = "pcan"
    channel: str = "PCAN_USBBUS1"
    bitrate: int = 500000
    can_id_tx: int = 0x1001
    can_id_rx: Optional[int] = 0x00000001
    node_id: int = 0x01
    is_extended_id: bool = True
    inter_frame_delay: float = 0.0
    rx_poll_interval: float = 0.01
    default_timeout: float = 0.8
    debug: bool = False


class PD42S1Motor:
    """PD42S1 private protocol transported over extended CAN frames."""

    FRAME_HEAD = 0xC5
    FRAME_TAIL = 0x5C
    COUNTS_PER_TURN = 51200

    CMD_READ_POSITION = 0x2A
    CMD_READ_RUNNING_STATE = 0x2C
    CMD_READ_IN_POSITION = 0x30
    CMD_ENABLE = 0xFA
    CMD_CLEAR_STATE = 0xFB
    CMD_BRAKE_STOP = 0xFC
    CMD_MOVE_REL = 0xE2

    # 只读查询允许承受偶发丢帧；运动命令绝不能套用此重试策略。
    READ_QUERY_MAX_ATTEMPTS = 3
    READ_QUERY_RETRY_DELAY_SECONDS = 0.05

    def __init__(
        self,
        config: PD42S1Config,
        event_logger: Optional[Callable[[str], None]] = None,
    ):
        self.config = config
        self.bus: Any = None
        self.can_id_rx = config.can_id_tx if config.can_id_rx is None else config.can_id_rx
        self._request_lock = threading.Lock()
        self._event_logger = event_logger
        self._request_sequence = 0

    def _log_event(self, message: str) -> None:
        if self._event_logger is None:
            return
        try:
            self._event_logger(message)
        except Exception:
            # Diagnostic logging must never break motor control.
            pass

    def open(self) -> None:
        if self.bus is not None:
            self._log_event("OPEN skipped: CAN is already connected")
            return
        if can is None:
            raise PD42S1Error(
                "缺少 python-can，无法连接 PCAN。请先执行: py -3 -m pip install python-can"
            )
        started = time.perf_counter()
        self._log_event(
            f"OPEN begin interface={self.config.interface} "
            f"channel={self.config.channel} bitrate={self.config.bitrate}"
        )
        try:
            self.bus = can.Bus(
                interface=self.config.interface,
                channel=self.config.channel,
                bitrate=self.config.bitrate,
            )
        except Exception as exc:
            elapsed_ms = (time.perf_counter() - started) * 1000.0
            self._log_event(f"OPEN error elapsed={elapsed_ms:.3f} ms: {exc!r}")
            raise
        elapsed_ms = (time.perf_counter() - started) * 1000.0
        self._log_event(f"OPEN ok elapsed={elapsed_ms:.3f} ms")

    def close(self) -> None:
        bus = self.bus
        self.bus = None
        if bus is not None:
            started = time.perf_counter()
            self._log_event("CLOSE begin")
            try:
                bus.shutdown()
            except Exception as exc:
                elapsed_ms = (time.perf_counter() - started) * 1000.0
                self._log_event(f"CLOSE error elapsed={elapsed_ms:.3f} ms: {exc!r}")
                raise
            elapsed_ms = (time.perf_counter() - started) * 1000.0
            self._log_event(f"CLOSE ok elapsed={elapsed_ms:.3f} ms")

    @staticmethod
    def _u16_be(value: int) -> bytes:
        return int(value).to_bytes(2, byteorder="big", signed=False)

    @staticmethod
    def _u32_be(value: int) -> bytes:
        return int(value).to_bytes(4, byteorder="big", signed=False)

    @staticmethod
    def _be_to_i32(data: bytes) -> int:
        return int.from_bytes(data, byteorder="big", signed=True)

    @staticmethod
    def _checksum(body: bytes) -> int:
        return sum(body) & 0xFF

    def _build_packet(self, function_code: int, data: bytes = b"") -> bytes:
        if not 0 <= self.config.node_id <= 0xFF:
            raise ValueError("node_id must be in the range 0..255")
        body = bytes((self.FRAME_HEAD, self.config.node_id, function_code)) + data
        return body + bytes((self._checksum(body), self.FRAME_TAIL))

    def _validate_packet(self, packet: bytes) -> None:
        if len(packet) < 5:
            raise PD42S1ProtocolError(f"packet too short: {packet.hex(' ')}")
        if packet[0] != self.FRAME_HEAD or packet[-1] != self.FRAME_TAIL:
            raise PD42S1ProtocolError(f"invalid packet boundary: {packet.hex(' ')}")
        if self._checksum(packet[:-2]) != packet[-2]:
            raise PD42S1ProtocolError(f"checksum error: {packet.hex(' ')}")

    def _require_bus(self):
        if self.bus is None:
            raise PD42S1Error("CAN 尚未连接")
        return self.bus

    def _send_packet(self, packet: bytes) -> None:
        bus = self._require_bus()
        for offset in range(0, len(packet), 8):
            chunk = packet[offset:offset + 8]
            message = can.Message(
                arbitration_id=self.config.can_id_tx,
                is_extended_id=self.config.is_extended_id,
                data=chunk,
            )
            frame_number = (offset // 8) + 1
            started = time.perf_counter()
            self._log_event(
                f"TX begin frame={frame_number} id=0x{self.config.can_id_tx:08X} "
                f"dlc={len(chunk)} data={chunk.hex(' ').upper()}"
            )
            try:
                bus.send(message)
            except Exception as exc:
                elapsed_ms = (time.perf_counter() - started) * 1000.0
                self._log_event(
                    f"TX error frame={frame_number} elapsed={elapsed_ms:.3f} ms: {exc!r}"
                )
                raise
            elapsed_ms = (time.perf_counter() - started) * 1000.0
            self._log_event(f"TX ok frame={frame_number} elapsed={elapsed_ms:.3f} ms")
            if self.config.debug:
                print(f"PD42S1 TX {chunk.hex(' ').upper()}")
            if self.config.inter_frame_delay > 0:
                time.sleep(self.config.inter_frame_delay)

    def _recv_packet(self, expected_function: int, timeout: Optional[float] = None) -> bytes:
        bus = self._require_bus()
        effective_timeout = self.config.default_timeout if timeout is None else timeout
        started = time.perf_counter()
        deadline = time.monotonic() + effective_timeout
        buffer = bytearray()
        ignored_id_count = 0

        self._log_event(
            f"RX wait func=0x{expected_function:02X} timeout={effective_timeout:.3f} s "
            f"expected_id=0x{self.can_id_rx:08X}"
        )

        while time.monotonic() < deadline:
            remaining = max(0.0, deadline - time.monotonic())
            try:
                message = bus.recv(timeout=min(self.config.rx_poll_interval, remaining))
            except Exception as exc:
                elapsed_ms = (time.perf_counter() - started) * 1000.0
                self._log_event(f"RX error elapsed={elapsed_ms:.3f} ms: {exc!r}")
                raise
            if message is None:
                continue
            if self.can_id_rx is not None and message.arbitration_id != self.can_id_rx:
                ignored_id_count += 1
                continue

            chunk = bytes(message.data)
            buffer.extend(chunk)
            elapsed_ms = (time.perf_counter() - started) * 1000.0
            frame_type = "EXT" if getattr(message, "is_extended_id", False) else "STD"
            self._log_event(
                f"RX frame elapsed={elapsed_ms:.3f} ms id=0x{message.arbitration_id:08X} "
                f"type={frame_type} dlc={len(chunk)} data={chunk.hex(' ').upper()}"
            )
            if self.config.debug:
                print(f"PD42S1 RX {chunk.hex(' ').upper()}")

            while buffer and buffer[0] != self.FRAME_HEAD:
                del buffer[0]

            for end_index, value in enumerate(buffer):
                if value != self.FRAME_TAIL:
                    continue
                candidate = bytes(buffer[:end_index + 1])
                try:
                    self._validate_packet(candidate)
                except PD42S1ProtocolError:
                    continue
                del buffer[:end_index + 1]
                if candidate[2] == expected_function:
                    elapsed_ms = (time.perf_counter() - started) * 1000.0
                    self._log_event(
                        f"RX packet ok func=0x{expected_function:02X} "
                        f"elapsed={elapsed_ms:.3f} ms ignored_ids={ignored_id_count} "
                        f"data={candidate.hex(' ').upper()}"
                    )
                    return candidate
                self._log_event(
                    f"RX packet skipped expected_func=0x{expected_function:02X} "
                    f"actual_func=0x{candidate[2]:02X} data={candidate.hex(' ').upper()}"
                )
                break

        elapsed_ms = (time.perf_counter() - started) * 1000.0
        self._log_event(
            f"RX timeout func=0x{expected_function:02X} elapsed={elapsed_ms:.3f} ms "
            f"ignored_ids={ignored_id_count} partial={bytes(buffer).hex(' ').upper() or '-'}"
        )
        raise PD42S1TimeoutError(
            f"等待电机响应超时，功能码 0x{expected_function:02X}，"
            f"已等待 {elapsed_ms:.1f} ms"
        )

    def _request(self, function_code: int, data: bytes = b"") -> bytes:
        with self._request_lock:
            self._request_sequence += 1
            request_id = self._request_sequence
            packet = self._build_packet(function_code, data)
            started = time.perf_counter()
            self._log_event(
                f"REQ #{request_id} begin func=0x{function_code:02X} "
                f"payload={data.hex(' ').upper() or '-'}"
            )
            try:
                self._send_packet(packet)
                response = self._recv_packet(function_code)
            except Exception as exc:
                elapsed_ms = (time.perf_counter() - started) * 1000.0
                self._log_event(
                    f"REQ #{request_id} error func=0x{function_code:02X} "
                    f"elapsed={elapsed_ms:.3f} ms: {exc!r}"
                )
                raise
            elapsed_ms = (time.perf_counter() - started) * 1000.0
            self._log_event(
                f"REQ #{request_id} ok func=0x{function_code:02X} "
                f"elapsed={elapsed_ms:.3f} ms"
            )
            return response

    def _request_read_with_retry(self, function_code: int) -> bytes:
        """只对幂等的只读查询进行有限次数的通信超时重试。"""
        for attempt in range(1, self.READ_QUERY_MAX_ATTEMPTS + 1):
            try:
                return self._request(function_code)
            except PD42S1TimeoutError:
                if attempt >= self.READ_QUERY_MAX_ATTEMPTS:
                    self._log_event(
                        f"READ retry exhausted func=0x{function_code:02X} "
                        f"attempts={self.READ_QUERY_MAX_ATTEMPTS}"
                    )
                    raise

                self._log_event(
                    f"READ retry func=0x{function_code:02X} "
                    f"next_attempt={attempt + 1}/{self.READ_QUERY_MAX_ATTEMPTS} "
                    f"delay={self.READ_QUERY_RETRY_DELAY_SECONDS * 1000.0:.0f} ms"
                )
                time.sleep(self.READ_QUERY_RETRY_DELAY_SECONDS)

        raise AssertionError("unreachable read retry path")

    def _ensure_ok(self, response: bytes) -> None:
        if len(response) < 4 or response[3] != 0x01:
            result = response[3] if len(response) > 3 else -1
            function_code = response[2] if len(response) > 2 else -1
            self._log_event(
                f"DEVICE rejected func=0x{function_code:02X} result=0x{result:02X} "
                f"data={response.hex(' ').upper()}"
            )
            raise PD42S1DeviceError(function_code, result, response)
        self._log_event(
            f"DEVICE accepted func=0x{response[2]:02X} result=0x{response[3]:02X}"
        )

    def enable_motor(self) -> int:
        response = self._request(self.CMD_ENABLE, bytes((0x00,)))
        self._ensure_ok(response)
        return response[4]

    def disable_motor(self) -> int:
        response = self._request(self.CMD_ENABLE, bytes((0x01,)))
        self._ensure_ok(response)
        return response[4]

    def clear_state(self) -> None:
        response = self._request(self.CMD_CLEAR_STATE)
        self._ensure_ok(response)

    def brake_stop(self, auto_clear: bool = False, clear_delay: float = 0.05) -> None:
        response = self._request(self.CMD_BRAKE_STOP)
        self._ensure_ok(response)
        if auto_clear:
            time.sleep(clear_delay)
            self.clear_state()

    def read_position_counts(self) -> int:
        response = self._request_read_with_retry(self.CMD_READ_POSITION)
        self._ensure_ok(response)
        if len(response) < 10:
            raise PD42S1ProtocolError(f"position response too short: {response.hex(' ')}")
        return self._be_to_i32(response[4:8])

    def read_running_state(self) -> int:
        response = self._request_read_with_retry(self.CMD_READ_RUNNING_STATE)
        self._ensure_ok(response)
        if len(response) < 7:
            raise PD42S1ProtocolError(
                f"running-state response too short: {response.hex(' ')}"
            )
        return response[4]

    def read_in_position(self) -> bool:
        response = self._request_read_with_retry(self.CMD_READ_IN_POSITION)
        self._ensure_ok(response)
        if len(response) < 7:
            raise PD42S1ProtocolError(
                f"in-position response too short: {response.hex(' ')}"
            )
        return response[4] == 0x01

    def move_relative_deg(self, delta_deg: float, speed_rpm: int, accel: int = 100) -> None:
        counts = round(delta_deg / 360.0 * self.COUNTS_PER_TURN)
        self.move_relative_counts(counts, speed_rpm, accel)

    def move_relative_counts(self, delta_counts: int, speed_rpm: int, accel: int = 100) -> None:
        if not 1 <= speed_rpm <= 400:
            raise ValueError("speed_rpm must be in the range 1..400")
        if not 0 <= accel <= 200:
            raise ValueError("accel must be in the range 0..200")

        direction = 0x00 if delta_counts >= 0 else 0x01
        payload = (
            bytes((direction, accel))
            + self._u16_be(speed_rpm)
            + self._u32_be(abs(int(delta_counts)))
        )
        response = self._request(self.CMD_MOVE_REL, payload)
        self._ensure_ok(response)
