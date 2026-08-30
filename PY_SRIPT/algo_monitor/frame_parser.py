import struct

from config import (
    BYTES_PER_FLOAT,
    BYTES_PER_VALUE,
    FRAME_HEADER_SIZE,
    FRAME_MAGIC,
    FRAME_TYPE_COMMAND_ACK,
    FRAME_TYPE_CAPSENSE_NSUB_TIER_STATUS,
    FRAME_TYPE_CAPSENSE_MATRIX_CONFIG_STATUS,
    FRAME_TYPE_CHANNEL_4567_SIGNAL_SUM,
    FRAME_TYPE_DEBUG,
    FRAME_TYPE_FORCE_VECTOR,
    FRAME_TYPE_FINGER_PAD_FORCE_VECTOR,
    FRAME_TYPE_RUN_FORCE,
    FRAME_TYPE_SIGNAL,
    FRAME_VERSION,
)


class AlgoFrameParser:
    def __init__(self):
        self._buffer = bytearray()

    def feed(self, data):
        self._buffer.extend(data)
        frames = []

        while True:
            magic_index = self._buffer.find(FRAME_MAGIC)
            if magic_index < 0:
                max_prefix = max(0, len(self._buffer) - (len(FRAME_MAGIC) - 1))
                if max_prefix:
                    del self._buffer[:max_prefix]
                break

            if magic_index > 0:
                del self._buffer[:magic_index]

            if len(self._buffer) < FRAME_HEADER_SIZE:
                break

            magic, version, frame_type, device, channel_count, payload_len = struct.unpack_from(
                "<4sBBBBH",
                self._buffer,
                0,
            )
            if magic != FRAME_MAGIC or version != FRAME_VERSION:
                del self._buffer[0]
                continue

            frame_size = FRAME_HEADER_SIZE + payload_len
            if len(self._buffer) < frame_size:
                break

            payload = bytes(self._buffer[FRAME_HEADER_SIZE:frame_size])
            frame = self._parse_payload(frame_type, device, channel_count, payload_len, payload)
            if frame is not None:
                frames.append(frame)
            del self._buffer[:frame_size]

        return frames

    def _parse_payload(self, frame_type, device, channel_count, payload_len, payload):
        if frame_type == FRAME_TYPE_CHANNEL_4567_SIGNAL_SUM:
            if channel_count != 4 or payload_len != 4:
                return None
            return {
                "type": "channel_4567_signal_sum",
                "device": device,
                "channel_count": channel_count,
                "signal_sum": struct.unpack("<I", payload)[0],
            }

        if frame_type == FRAME_TYPE_COMMAND_ACK:
            if channel_count != 0 or payload_len != 1:
                return None
            return {
                "type": "command_ack",
                "device": device,
                "result": payload[0],
            }

        if frame_type == FRAME_TYPE_RUN_FORCE:
            if channel_count == 0 or payload_len != 28:
                return None
            (
                vector_count,
                calibration_mask,
                force1_normal,
                force1_tangential,
                force1_direction,
                force2_normal,
                force2_tangential,
                force2_direction,
            ) = struct.unpack("<BB2x6f", payload)
            return {
                "type": "run_force",
                "device": device,
                "channel_count": channel_count,
                "vector_count": vector_count,
                "calibration_mask": calibration_mask,
                "vectors": (
                    (force1_normal, force1_tangential, force1_direction),
                    (force2_normal, force2_tangential, force2_direction),
                ),
            }

        if frame_type in (FRAME_TYPE_FORCE_VECTOR, FRAME_TYPE_FINGER_PAD_FORCE_VECTOR):
            if channel_count == 0 or payload_len != 14 * BYTES_PER_FLOAT:
                return None
            (
                theta,
                tangential_force,
                confidence,
                normal_force,
                cop_x,
                cop_y,
                diff_x,
                diff_y,
                force_x,
                force_y,
                p00,
                p01,
                p10,
                p11,
            ) = struct.unpack("<14f", payload)
            return {
                "type": "force_vector" if frame_type == FRAME_TYPE_FORCE_VECTOR else "finger_pad_force_vector",
                "device": device,
                "channel_count": channel_count,
                "theta": theta,
                "tangential_force": tangential_force,
                "confidence": confidence,
                "normal_force": normal_force,
                "cop_x": cop_x,
                "cop_y": cop_y,
                "diff_x": diff_x,
                "diff_y": diff_y,
                "force_x": force_x,
                "force_y": force_y,
                "p00": p00,
                "p01": p01,
                "p10": p10,
                "p11": p11,
            }

        if frame_type == FRAME_TYPE_CAPSENSE_NSUB_TIER_STATUS:
            if channel_count != 8 or payload_len != 20:
                return None
            requested_nsub = struct.unpack_from("<H", payload, 0)[0]
            actual_nsub = struct.unpack_from("<8H", payload, 2)
            return {
                "type": "capsense_nsub_tier_status",
                "device": device,
                "channel_count": channel_count,
                "requested_nsub": requested_nsub,
                "actual_nsub": actual_nsub,
                "pending": bool(payload[18]),
                "result": payload[19],
            }

        if frame_type == FRAME_TYPE_CAPSENSE_MATRIX_CONFIG_STATUS:
            if channel_count != 4 or payload_len != 12:
                return None
            requested_nsub, requested_tx_clk_div = struct.unpack_from("<HH", payload, 0)
            actual_nsub, actual_tx_clk_div = struct.unpack_from("<HH", payload, 5)
            return {
                "type": "capsense_matrix_config_status",
                "device": device,
                "channel_count": channel_count,
                "requested_nsub": requested_nsub,
                "requested_tx_clk_div": requested_tx_clk_div,
                "requested_ref_cdac": payload[4],
                "actual_nsub": actual_nsub,
                "actual_tx_clk_div": actual_tx_clk_div,
                "actual_ref_cdac": payload[9],
                "pending": bool(payload[10]),
                "result": payload[11],
            }

        if frame_type == FRAME_TYPE_DEBUG:
            return self._parse_debug_payload(device, channel_count, payload_len, payload)

        expected_values = self._expected_value_count(frame_type, channel_count)
        if expected_values is None or payload_len != expected_values * BYTES_PER_VALUE:
            return None

        values = struct.unpack("<" + ("H" * expected_values), payload)
        if frame_type == FRAME_TYPE_SIGNAL:
            return {
                "type": "signal",
                "device": device,
                "channel_count": channel_count,
                "signal": values[:channel_count],
            }

    def _parse_debug_payload(self, device, channel_count, payload_len, payload):
        expected_payload_len = channel_count * ((5 * BYTES_PER_VALUE) + (2 * 4))
        if channel_count == 0 or payload_len != expected_payload_len:
            return None

        offset = 0

        def read_u16_array():
            nonlocal offset
            values = struct.unpack_from("<" + ("H" * channel_count), payload, offset)
            offset += channel_count * BYTES_PER_VALUE
            return values

        def read_i32_array(divisor):
            nonlocal offset
            values = struct.unpack_from("<" + ("i" * channel_count), payload, offset)
            offset += channel_count * 4
            return tuple(value / divisor for value in values)

        raw = read_u16_array()
        baseline = read_u16_array()
        signal = read_u16_array()
        fast_k_percent = read_i32_array(100.0)
        slow_k_percent = read_i32_array(100.0)
        noise = read_u16_array()
        state = read_u16_array()

        return {
            "type": "debug",
            "device": device,
            "channel_count": channel_count,
            "raw": raw,
            "baseline": baseline,
            "signal": signal,
            "fast_k_percent": fast_k_percent,
            "slow_k_percent": slow_k_percent,
            "noise": noise,
            "state": state,
        }

    def _expected_value_count(self, frame_type, channel_count):
        if channel_count == 0:
            return None
        if frame_type == FRAME_TYPE_SIGNAL:
            return channel_count
        return None
