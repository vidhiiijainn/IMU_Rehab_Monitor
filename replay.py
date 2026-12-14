"""
replay.py  -  play a recorded CSV back as if the sensors were live
==================================================================

ReplayReader behaves like imu_reader.SensorReader (same queue, same
messages), but instead of a serial port it reads one sensor's rows from a
CSV made by recorder.py and sends them at the original speed (or faster).
The dashboard cannot tell the difference, so the live rep counter can be
tested and demonstrated without the IMUs plugged in:

    python3 app.py --replay recordings/curl_normal.csv
    python3 app.py --replay recordings/curl_fast.csv --speed 2

Timing comes from the sensor's own clock (device_ms) saved in the file.
"""

from __future__ import annotations

import csv
import queue
import threading
import time
from typing import Dict, List, Optional, Tuple

from imu_reader import ImuSample

Vec3 = Tuple[float, float, float]


def read_header(path: str) -> Dict[str, str]:
    """The '# key = value' lines at the top of a recording, as a dict,
    e.g. {'tare A gravity direction': '0.0238 -0.0735 0.9970', ...}."""
    header: Dict[str, str] = {}
    with open(path) as f:
        for line in f:
            if not line.startswith("#"):
                break
            text = line[1:].strip()
            if "=" in text:
                key, value = text.split("=", 1)
                header[key.strip()] = value.strip()
    return header


def sensors_in(path: str) -> List[str]:
    """Which sensors (A, B) have rows in the file, in order."""
    with open(path, newline="") as f:
        names = {row["sensor"] for row in csv.DictReader(l for l in f if not l.startswith("#"))}
    return sorted(names)


def header_vec(header: Dict[str, str], key: str) -> Optional[Vec3]:
    """A 3-number header value (tare direction or gyro bias), or None."""
    if key not in header:
        return None
    return tuple(float(v) for v in header[key].split()[:3])  # type: ignore[return-value]


class ReplayReader(threading.Thread):
    """Drop-in stand-in for SensorReader that plays back a CSV file."""

    def __init__(self, name: str, path: str, speed: float = 1.0) -> None:
        super().__init__(name=f"replay-{name}", daemon=True)
        self.sensor_name = name
        self.path = path
        self.speed = max(speed, 0.01)
        self.queue: "queue.Queue[tuple]" = queue.Queue()
        self._stop_event = threading.Event()

    def stop(self) -> None:
        self._stop_event.set()

    def _rows(self):
        with open(self.path, newline="") as f:
            for row in csv.DictReader(l for l in f if not l.startswith("#")):
                if row["sensor"] == self.sensor_name:
                    yield row

    def run(self) -> None:
        f = lambda row, *cols: tuple(float(row[c]) for c in cols)
        self.queue.put(("info", "replaying " + self.path.split("/")[-1]))
        start_wall: Optional[float] = None
        start_ms = 0
        for row in self._rows():
            if self._stop_event.is_set():
                return
            ms = int(row["device_ms"])
            if start_wall is None:
                start_wall, start_ms = time.perf_counter(), ms
            # Wait until this sample's time comes (scaled by --speed)
            due = start_wall + (ms - start_ms) / 1000.0 / self.speed
            delay = due - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            self.queue.put(("sample", ImuSample(
                host_time=time.perf_counter(), device_time_ms=ms,
                accel=f(row, "ax_m_s2", "ay_m_s2", "az_m_s2"),
                gyro=f(row, "gx_dps", "gy_dps", "gz_dps"),
                quat=f(row, "qw", "qx", "qy", "qz"),
                euler=f(row, "angX_deg", "angY_deg", "angZ_deg"))))
        self.queue.put(("info", "replay finished"))
