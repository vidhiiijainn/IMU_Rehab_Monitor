"""
recorder.py  -  save IM948 samples to a CSV file
=================================================

One CSV per recording, one row per sample. Both sensors go into the same
file, with a "sensor" column (A or B), so a recording of a set of reps keeps
both sensors on one shared time axis. To split them later:

    import pandas as pd
    df = pd.read_csv("recordings/....csv", comment="#")
    a = df[df.sensor == "A"]

Columns
-------
t_s            host time since the recording started [s] (shared by A and B)
sensor         "A" or "B"
device_ms      the sensor's own clock since power-on [ms] (most precise
               timing for ONE sensor; the two sensors' clocks are not synced)
ax..az         acceleration incl. gravity [m/s^2]
gx..gz         angular rate [deg/s]
qw..qz         orientation quaternion (sensor -> world)
angX..angZ     Euler angles from the sensor's own fusion [deg]

The first lines start with "#" and record the date, label and ports, so the
file explains itself later (use comment="#" when reading it with pandas).
"""

from __future__ import annotations

import csv
import os
import re
import time
from datetime import datetime
from typing import Dict, Optional

from imu_reader import ImuSample

COLUMNS = ["t_s", "sensor", "device_ms",
           "ax_m_s2", "ay_m_s2", "az_m_s2",
           "gx_dps", "gy_dps", "gz_dps",
           "qw", "qx", "qy", "qz",
           "angX_deg", "angY_deg", "angZ_deg"]


class CsvRecorder:
    """Open with start(), add rows with write(), close with stop()."""

    def __init__(self, folder: str = "recordings") -> None:
        self.folder = folder
        self.path: Optional[str] = None
        self.rows = 0
        self._file = None
        self._writer = None
        self._t0 = 0.0

    @property
    def active(self) -> bool:
        return self._file is not None

    def note(self, text: str) -> None:
        """Write a '# ...' line (e.g. 'tare A' or 'cutoff 3 Hz') at the
        current position, so offline analysis knows when it happened."""
        if self._file is not None:
            self._file.write(f"# t={time.perf_counter() - self._t0:.3f} {text}\n")

    def start(self, label: str, ports: Dict[str, str], extra=()) -> str:
        """Create a new file named <date>_<time>_<label>.csv and return its path."""
        os.makedirs(self.folder, exist_ok=True)
        safe = re.sub(r"[^A-Za-z0-9_-]+", "_", label.strip()) or "recording"
        stamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        self.path = os.path.join(self.folder, f"{stamp}_{safe}.csv")
        self._file = open(self.path, "w", newline="")
        self._file.write(f"# IM948 recording {stamp}, label: {label.strip()}\n")
        for name, port in ports.items():
            self._file.write(f"# sensor {name} = {port}\n")
        for line in extra:                       # processing settings at start
            self._file.write(f"# {line}\n")
        self._writer = csv.writer(self._file)
        self._writer.writerow(COLUMNS)
        self._t0 = time.perf_counter()
        self.rows = 0
        return self.path

    def write(self, sensor: str, s: ImuSample) -> None:
        if self._writer is None:
            return
        if s.host_time < self._t0:
            return          # arrived before Record was pressed (still in the queue)
        acc = s.accel or (float("nan"),) * 3
        gyr = s.gyro or (float("nan"),) * 3
        q = s.quat or (float("nan"),) * 4
        eul = s.euler or (float("nan"),) * 3
        self._writer.writerow(
            [f"{s.host_time - self._t0:.4f}", sensor, s.device_time_ms]
            + [f"{v:.4f}" for v in (*acc, *gyr)]
            + [f"{v:.5f}" for v in q]
            + [f"{v:.3f}" for v in eul])
        self.rows += 1

    def stop(self) -> Optional[str]:
        """Close the file and return its path."""
        if self._file is not None:
            self._file.close()
        self._file = self._writer = None
        return self.path
