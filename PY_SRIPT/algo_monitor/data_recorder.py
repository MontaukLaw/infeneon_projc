import csv
import json
import threading
import time
from datetime import datetime
from pathlib import Path


class SerialDataRecorder:
    """Record every parsed serial frame and export it as a flattened CSV."""

    def __init__(self, output_dir=None):
        base_dir = Path(__file__).resolve().parent
        self.output_dir = Path(output_dir) if output_dir else base_dir / "recordings"
        self._lock = threading.Lock()
        self._file = None
        self._temp_path = None
        self._started_at = 0.0
        self._started_stamp = ""
        self._row_count = 0

    @property
    def is_recording(self):
        with self._lock:
            return self._file is not None

    def start(self):
        with self._lock:
            if self._file is not None:
                return False

            self.output_dir.mkdir(parents=True, exist_ok=True)
            now = datetime.now()
            self._started_at = time.time()
            self._started_stamp = now.strftime("%Y%m%d_%H%M%S_%f")[:-3]
            self._temp_path = self.output_dir / f".sensor_data_{self._started_stamp}.jsonl"
            self._file = self._temp_path.open("w", encoding="utf-8", newline="\n")
            self._row_count = 0
            return True

    def record(self, frame):
        with self._lock:
            if self._file is None:
                return

            now = time.time()
            record = {
                "timestamp": datetime.fromtimestamp(now).isoformat(timespec="milliseconds"),
                "elapsed_s": round(now - self._started_at, 6),
                "sequence": self._row_count,
            }
            record.update(frame)
            self._file.write(json.dumps(record, ensure_ascii=False, separators=(",", ":")) + "\n")
            self._row_count += 1

    def stop(self):
        with self._lock:
            if self._file is None:
                return None, 0

            self._file.flush()
            self._file.close()
            self._file = None
            temp_path = self._temp_path
            row_count = self._row_count
            output_path = self.output_dir / f"sensor_data_{self._started_stamp}.csv"
            self._temp_path = None

        self._convert_to_csv(temp_path, output_path)
        temp_path.unlink()
        return output_path, row_count

    @staticmethod
    def _flatten(value, prefix=""):
        flattened = {}

        if isinstance(value, dict):
            for key, item in value.items():
                child_prefix = f"{prefix}_{key}" if prefix else str(key)
                flattened.update(SerialDataRecorder._flatten(item, child_prefix))
        elif isinstance(value, (list, tuple)):
            for index, item in enumerate(value):
                child_prefix = f"{prefix}_{index}" if prefix else str(index)
                flattened.update(SerialDataRecorder._flatten(item, child_prefix))
        else:
            flattened[prefix] = value

        return flattened

    @classmethod
    def _convert_to_csv(cls, temp_path, output_path):
        field_names = []
        known_fields = set()

        with temp_path.open("r", encoding="utf-8") as source:
            for line in source:
                row = cls._flatten(json.loads(line))
                for field_name in row:
                    if field_name not in known_fields:
                        known_fields.add(field_name)
                        field_names.append(field_name)

        with temp_path.open("r", encoding="utf-8") as source, output_path.open("w", encoding="utf-8-sig", newline="") as target:
            writer = csv.DictWriter(target, fieldnames=field_names, extrasaction="ignore")
            writer.writeheader()
            for line in source:
                writer.writerow(cls._flatten(json.loads(line)))
