import threading
import time
from collections import deque

from config import CHANNEL_COUNT, DEFAULT_HISTORY_LENGTH


RX_FPS_WINDOW_SECONDS = 1.0
RX_FPS_STALE_SECONDS = 0.5


def _make_run_force_vector(frame, region, now):
    normal_force, tangential_force, theta = frame["vectors"][region]
    return {
        "source": "run",
        "device": frame["device"],
        "channel_count": frame["channel_count"],
        "normal_force": normal_force,
        "tangential_force": tangential_force,
        "theta": theta,
        "calibration_valid": bool(frame["calibration_mask"] & (1 << region)),
        "timestamp": now,
    }


class AlgoDataBuffer:
    def __init__(self, sample_count=DEFAULT_HISTORY_LENGTH):
        self._lock = threading.Lock()
        self._sample_count = sample_count
        self._channel_count = CHANNEL_COUNT
        self._raw = self._make_channels(self._channel_count, sample_count)
        self._baseline = self._make_channels(self._channel_count, sample_count)
        self._signal = self._make_channels(self._channel_count, sample_count)
        self._fast_k_percent = self._make_channels(self._channel_count, sample_count)
        self._slow_k_percent = self._make_channels(self._channel_count, sample_count)
        self._state_history = self._make_channels(self._channel_count, sample_count)
        self._channel_4567_signal_sum = deque([0] * sample_count, maxlen=sample_count)
        self._noise = [0] * self._channel_count
        self._states = [0] * self._channel_count
        self._force_vector = None
        self._finger_pad_force_vector = None
        self._frame_times = deque(maxlen=300)
        self._latest_sensor_frame_time = None
        self._latest_sensor_has_raw = False
        self._total_frames = 0
        self._version = 0

    def append_frame(self, frame):
        now = time.perf_counter()

        with self._lock:
            if frame["type"] == "channel_4567_signal_sum":
                self._channel_4567_signal_sum.append(frame["signal_sum"])
                self._version += 1
                return

            if frame["type"] == "run_force":
                self._force_vector = _make_run_force_vector(frame, 0, now)
                if frame["vector_count"] > 1:
                    self._finger_pad_force_vector = _make_run_force_vector(frame, 1, now)
                else:
                    self._finger_pad_force_vector = None
                self._version += 1
                return

            if frame["type"] in ("force_vector", "finger_pad_force_vector"):
                target = "_force_vector" if frame["type"] == "force_vector" else "_finger_pad_force_vector"
                vector = dict(frame)
                vector["source"] = "debug"
                vector["timestamp"] = now
                setattr(self, target, vector)
                self._version += 1
                return

            channel_count = int(frame["channel_count"])
            self._set_channel_count_locked(channel_count)
            self._frame_times.append(now)
            self._latest_sensor_frame_time = now
            self._latest_sensor_has_raw = frame["type"] == "debug"

            if frame["type"] == "debug":
                raw_values = frame["raw"]
                baseline_values = frame["baseline"]
                signal_values = frame["signal"]
                fast_k_percent_values = frame["fast_k_percent"]
                slow_k_percent_values = frame["slow_k_percent"]
                self._noise = list(frame["noise"])
                self._states = list(frame["state"])
            else:
                signal_values = frame["signal"]
                raw_values = [0] * channel_count
                baseline_values = [0] * channel_count
                fast_k_percent_values = [0.0] * channel_count
                slow_k_percent_values = [0.0] * channel_count
                self._noise = [0] * channel_count
                self._states = [0] * channel_count

            for channel in range(channel_count):
                self._raw[channel].append(raw_values[channel])
                self._baseline[channel].append(baseline_values[channel])
                self._signal[channel].append(signal_values[channel])
                self._fast_k_percent[channel].append(fast_k_percent_values[channel])
                self._slow_k_percent[channel].append(slow_k_percent_values[channel])
                self._state_history[channel].append(self._states[channel])
            self._total_frames += 1
            self._version += 1

    def snapshot(self):
        with self._lock:
            channel_count = self._channel_count
            raw = [list(channel) for channel in self._raw]
            baseline = [list(channel) for channel in self._baseline]
            signal = [list(channel) for channel in self._signal]
            fast_k_percent = [list(channel) for channel in self._fast_k_percent]
            slow_k_percent = [list(channel) for channel in self._slow_k_percent]
            channel_4567_signal_sum = list(self._channel_4567_signal_sum)
            noise = list(self._noise)
            states = list(self._states)
            state_history = [list(channel) for channel in self._state_history]
            fps = self._calculate_fps_locked()
            total_frames = self._total_frames
            sample_count = self._sample_count
            force_vector = dict(self._force_vector) if self._force_vector is not None else None
            finger_pad_force_vector = dict(self._finger_pad_force_vector) if self._finger_pad_force_vector is not None else None
            version = self._version
        return raw, baseline, signal, fast_k_percent, slow_k_percent, channel_4567_signal_sum, noise, states, state_history, fps, total_frames, sample_count, channel_count, force_vector, finger_pad_force_vector, version

    def latest_sensor_sample(self):
        """返回自动测试需要的最新通道数据，避免复制整段绘图历史。"""
        with self._lock:
            if self._latest_sensor_frame_time is None:
                return None
            return {
                "sequence": self._total_frames,
                "channel_count": self._channel_count,
                "raw": tuple(channel[-1] for channel in self._raw),
                "baseline": tuple(channel[-1] for channel in self._baseline),
                "signal": tuple(channel[-1] for channel in self._signal),
                "fast_k_percent": tuple(channel[-1] for channel in self._fast_k_percent),
                "slow_k_percent": tuple(channel[-1] for channel in self._slow_k_percent),
                "noise": tuple(self._noise),
                "state": tuple(self._states),
                "has_raw": self._latest_sensor_has_raw,
                "age_seconds": time.perf_counter() - self._latest_sensor_frame_time,
            }

    def set_sample_count(self, sample_count):
        with self._lock:
            if sample_count == self._sample_count:
                return
            self._sample_count = sample_count
            self._raw = [self._resize_channel(channel, sample_count) for channel in self._raw]
            self._baseline = [self._resize_channel(channel, sample_count) for channel in self._baseline]
            self._signal = [self._resize_channel(channel, sample_count) for channel in self._signal]
            self._fast_k_percent = [self._resize_channel(channel, sample_count) for channel in self._fast_k_percent]
            self._slow_k_percent = [self._resize_channel(channel, sample_count) for channel in self._slow_k_percent]
            self._state_history = [self._resize_channel(channel, sample_count) for channel in self._state_history]
            self._channel_4567_signal_sum = self._resize_channel(self._channel_4567_signal_sum, sample_count)
            self._version += 1

    def _set_channel_count_locked(self, channel_count):
        if channel_count == self._channel_count:
            return
        self._channel_count = channel_count
        self._raw = self._make_channels(channel_count, self._sample_count)
        self._baseline = self._make_channels(channel_count, self._sample_count)
        self._signal = self._make_channels(channel_count, self._sample_count)
        self._fast_k_percent = self._make_channels(channel_count, self._sample_count)
        self._slow_k_percent = self._make_channels(channel_count, self._sample_count)
        self._state_history = self._make_channels(channel_count, self._sample_count)
        self._noise = [0] * channel_count
        self._states = [0] * channel_count

    def _make_channels(self, channel_count, sample_count):
        return [deque([0] * sample_count, maxlen=sample_count) for _ in range(channel_count)]

    def _resize_channel(self, channel, sample_count):
        values = list(channel)[-sample_count:]
        if len(values) < sample_count:
            values = ([0] * (sample_count - len(values))) + values
        return deque(values, maxlen=sample_count)

    def _calculate_fps_locked(self):
        now = time.perf_counter()
        cutoff = now - RX_FPS_WINDOW_SECONDS
        while len(self._frame_times) > 2 and self._frame_times[1] < cutoff:
            self._frame_times.popleft()

        if len(self._frame_times) < 2:
            return 0.0
        if (now - self._frame_times[-1]) > RX_FPS_STALE_SECONDS:
            return 0.0
        elapsed = self._frame_times[-1] - self._frame_times[0]
        if elapsed <= 0:
            return 0.0
        return (len(self._frame_times) - 1) / elapsed
