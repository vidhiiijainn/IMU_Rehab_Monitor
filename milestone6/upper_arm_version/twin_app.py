#!/usr/bin/env python3
"""
twin_app.py  -  Milestone 6: live arm digital twin from two IM948 sensors
=========================================================================

Sensor A = upper arm, sensor B = forearm. Each sensor's on-board fusion
gives its orientation as a quaternion (q rotates sensor -> world). The
elbow angle is the rotation of the forearm RELATIVE to the upper arm,

    q_rel = conj(q_upper) * q_forearm

measured from a calibrated pose with the arm straight (0 degrees).
The maths and the arm drawing are in digital_twin.py
(ElbowMotionTracker + ArmTwin). This file only:
  1. reads both sensors (imu_reader.SensorReader, one thread + queue each,
     the same reader the main Rehab Monitor uses)
  2. pairs each forearm sample with the newest upper-arm sample
  3. feeds the pair into ElbowMotionTracker and shows the result live:
     the arm drawing, the angle, the rep count and a 10 s angle plot

Using it
--------
  1. Strap sensor A on the upper arm and sensor B on the forearm.
  2. Start the app. It finds both USB ports by itself.
  3. Calibrate (hold still for each):
       "1. Arm down & straight"   arm hanging at your side, elbow straight
                                  -> elbow 0 deg and upper arm 0 deg
       "2. Arm level (optional)"  raise the straight arm forward to level
                                  -> upper arm 90 deg; gives forward/backward
       "Elbow straight now"       re-zero only the elbow, arm anywhere
  4. Do curls. A rep = bend past the flexion target (default 120 deg),
     then straighten below the extension target (default 20 deg).
  5. Optional: type a label and press "Record". Every raw sample from both
     sensors goes into recordings/<date>_<time>_<label>.csv (same format as
     the main Rehab Monitor, so replay.py and pandas can read it). The
     calibration and each flexion/extension event are written as '#' lines.

If a cable comes loose, the sensor shows an error and the app reconnects it
by itself when the port is back (checked every 2 s).

Sensor A / B order does not change the angle (the relative rotation from
A to B has the same size as from B to A), so plugging the cables into the
"wrong" USB sockets is harmless; only the labels would be swapped.

Run
---
    python3 twin_app.py                       find both ports by itself
    python3 twin_app.py --ports /dev/cu.usbserial-130 /dev/cu.usbserial-1130
    python3 twin_app.py --demo                no sensors: simulated curls
    python3 twin_app.py --replay recordings/X.csv   play a 2-sensor recording
"""

from __future__ import annotations

import argparse
import math
import os
import queue
import sys
import threading
import time
from collections import deque
from typing import Dict, Optional, Tuple

import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtWidgets

from digital_twin import ArmTwin, ElbowMotionTracker
from imu_reader import ImuSample, RateMeter, SensorReader, find_ports
from recorder import CsvRecorder

REPORT_HZ = 100            # sensor report rate [Hz]
PLOT_SECONDS = 10.0        # width of the scrolling angle plot
RECONNECT_EVERY_S = 2.0    # how often to look for a lost sensor's port
MAX_PAIR_GAP_S = 0.05      # A and B samples further apart than this are not paired
ROLES = {"A": "upper arm", "B": "forearm"}


# ---------------------------------------------------------------------------
# Simulated sensors (--demo): lets you test the screen without the IMUs.
# ---------------------------------------------------------------------------

def _axis_angle(axis: Tuple[float, float, float], deg: float):
    half = math.radians(deg) / 2.0
    s = math.sin(half)
    return (math.cos(half), axis[0] * s, axis[1] * s, axis[2] * s)


class DemoReader(threading.Thread):
    """Stands in for SensorReader. Both sensors share one simulated arm:
    the body turns a little, the upper arm slowly rises 0 -> 90 -> 0 deg
    (horizontal) every 24 s, and the forearm curls 0 -> 140 -> 0 deg every
    4 s relative to it (rotations about the sensors' y axis)."""

    def __init__(self, name: str, start_time: float) -> None:
        super().__init__(name=f"demo-{name}", daemon=True)
        self.sensor_name = name
        self.t0 = start_time
        self.queue: "queue.Queue[tuple]" = queue.Queue()
        self._stop_event = threading.Event()

    def stop(self) -> None:
        self._stop_event.set()

    def run(self) -> None:
        from digital_twin import _multiply   # quaternion product
        self.queue.put(("info", "simulated sensor"))
        n = 0
        while not self._stop_event.is_set():
            t = n / REPORT_HZ
            sway = _axis_angle((0.0, 0.0, 1.0), 10.0 * math.sin(0.3 * t))   # body turns (yaw)
            raise_deg = 45.0 * (1.0 - math.cos(2.0 * math.pi * t / 24.0))    # upper arm 0..90 deg
            upper = _multiply(sway, _axis_angle((0.0, 1.0, 0.0), raise_deg))
            elbow = 70.0 * (1.0 - math.cos(2.0 * math.pi * t / 4.0))           # 0..140 deg
            q = upper if self.sensor_name == "A" else _multiply(upper, _axis_angle((0.0, 1.0, 0.0), elbow))
            self.queue.put(("sample", ImuSample(time.perf_counter(), int(t * 1000), quat=q)))
            n += 1
            delay = self.t0 + n / REPORT_HZ - time.perf_counter()
            if delay > 0:
                time.sleep(delay)


# ---------------------------------------------------------------------------
# The window
# ---------------------------------------------------------------------------

class TwinWindow(QtWidgets.QMainWindow):

    def __init__(self, readers: Dict[str, threading.Thread], source_text: Dict[str, str],
                 live: bool = False) -> None:
        super().__init__()
        self.setWindowTitle("IM948 Elbow Digital Twin (Milestone 6)")
        self.resize(1000, 640)

        self.readers = readers
        self.source_text = source_text                     # port name per sensor
        self.tracker = ElbowMotionTracker()
        self.latest: Dict[str, Optional[ImuSample]] = {"A": None, "B": None}
        self.rates = {name: RateMeter() for name in ROLES}
        self.info = {name: "starting..." for name in ROLES}
        self.errors: Dict[str, str] = {}
        self.angle: Optional[float] = None
        self.upper_angle: Optional[float] = None           # upper arm raised from hanging [deg]
        self.last_event: Optional[str] = None
        self.t_start = time.perf_counter()
        self.history: deque = deque(maxlen=int(PLOT_SECONDS * REPORT_HZ * 1.2))
        self.live = live                                   # real sensors: reconnect if lost
        self._last_reconnect = 0.0
        here = os.path.dirname(os.path.abspath(__file__))
        self.recorder = CsvRecorder(os.path.join(here, "recordings"))
        self._rec_start = 0.0

        self._build_ui()
        for reader in readers.values():
            reader.start()

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(33)                               # ~30 screen updates / s

    # ----------------------------------------------------------- layout --
    def _build_ui(self) -> None:
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        outer = QtWidgets.QVBoxLayout(central)

        top = QtWidgets.QHBoxLayout()
        outer.addLayout(top, stretch=3)

        # Left: the arm drawing, made bigger than its default size
        self.twin = ArmTwin()
        self.twin.setMinimumSize(420, 340)
        self.twin.setMaximumHeight(16777215)               # remove the 190 px cap
        top.addWidget(self.twin, stretch=3)

        # Right: numbers and buttons
        panel = QtWidgets.QFrame()
        panel.setFixedWidth(330)
        panel.setFrameShape(QtWidgets.QFrame.Shape.StyledPanel)
        lay = QtWidgets.QVBoxLayout(panel)
        top.addWidget(panel)

        self.banner = QtWidgets.QLabel()
        self.banner.setWordWrap(True)
        self.banner.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        lay.addWidget(self.banner)

        lay.addWidget(QtWidgets.QLabel("Elbow angle"))
        self.angle_label = QtWidgets.QLabel("--")
        self.angle_label.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        self.angle_label.setStyleSheet("font-size: 56px; font-weight: bold;")
        lay.addWidget(self.angle_label)

        lay.addWidget(QtWidgets.QLabel("Completed reps"))
        self.reps_label = QtWidgets.QLabel("0")
        self.reps_label.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        self.reps_label.setStyleSheet("font-size: 56px; font-weight: bold;")
        lay.addWidget(self.reps_label)

        self.next_label = QtWidgets.QLabel()
        self.next_label.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        self.next_label.setStyleSheet("font-size: 15px;")
        lay.addWidget(self.next_label)

        self.cal_btn = QtWidgets.QPushButton("1. Calibrate: arm down && straight")
        self.cal_btn.setStyleSheet("font-size: 15px; padding: 8px;")
        self.cal_btn.setToolTip("Arm hanging at your side, elbow straight, hold still")
        self.cal_btn.clicked.connect(self.calibrate)
        lay.addWidget(self.cal_btn)
        cal_row = QtWidgets.QHBoxLayout()
        self.level_btn = QtWidgets.QPushButton("2. Arm level (90°)")
        self.level_btn.setToolTip("Optional: raise the straight arm forward until level, hold still")
        self.level_btn.clicked.connect(self.calibrate_level)
        cal_row.addWidget(self.level_btn)
        self.elbow_btn = QtWidgets.QPushButton("Elbow straight now")
        self.elbow_btn.setToolTip("Re-zero only the elbow (arm in any position)")
        self.elbow_btn.clicked.connect(self.calibrate_elbow)
        cal_row.addWidget(self.elbow_btn)
        lay.addLayout(cal_row)
        self.cal_status = QtWidgets.QLabel("")
        self.cal_status.setWordWrap(True)
        self.cal_status.setStyleSheet("color: #555;")
        lay.addWidget(self.cal_status)

        self.reset_btn = QtWidgets.QPushButton("Reset reps")
        self.reset_btn.clicked.connect(self.reset_reps)
        lay.addWidget(self.reset_btn)

        # Rep targets (degrees); changes take effect at once
        form = QtWidgets.QFormLayout()
        self.flex_box = QtWidgets.QSpinBox()
        self.flex_box.setRange(30, 170)
        self.flex_box.setValue(int(self.tracker.flexion_target))
        self.flex_box.setSuffix(" °")
        self.flex_box.valueChanged.connect(self.targets_changed)
        self.ext_box = QtWidgets.QSpinBox()
        self.ext_box.setRange(0, 90)
        self.ext_box.setValue(int(self.tracker.extension_target))
        self.ext_box.setSuffix(" °")
        self.ext_box.valueChanged.connect(self.targets_changed)
        form.addRow("Bend past (flexion):", self.flex_box)
        form.addRow("Straighten below:", self.ext_box)
        lay.addLayout(form)
        self.upper_box = QtWidgets.QCheckBox("Move the upper arm too (sensor A tilt)")
        self.upper_box.setChecked(True)
        lay.addWidget(self.upper_box)
        self.upper_label = QtWidgets.QLabel("Upper arm raised: --")
        self.upper_label.setStyleSheet("font-size: 15px;")
        self.upper_label.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        lay.addWidget(self.upper_label)

        # Recording: label + Record/Stop button + where the file went
        rec_row = QtWidgets.QHBoxLayout()
        self.label_edit = QtWidgets.QLineEdit("twin_curls")
        self.label_edit.setToolTip("Name added to the CSV file name")
        rec_row.addWidget(self.label_edit)
        self.rec_btn = QtWidgets.QPushButton("● Record")
        self.rec_btn.setStyleSheet("font-weight: bold; padding: 6px;")
        self.rec_btn.clicked.connect(self.toggle_recording)
        rec_row.addWidget(self.rec_btn)
        lay.addLayout(rec_row)
        self.rec_status = QtWidgets.QLabel("Not recording")
        self.rec_status.setWordWrap(True)
        self.rec_status.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
        lay.addWidget(self.rec_status)

        lay.addStretch(1)
        self.status_label = QtWidgets.QLabel()
        self.status_label.setStyleSheet("font-family: Menlo, monospace; font-size: 11px;")
        self.status_label.setWordWrap(True)
        lay.addWidget(self.status_label)

        # Bottom: scrolling angle plot with the two target lines
        self.plot = pg.PlotWidget(background="w")
        self.plot.setLabel("left", "Angle", units="°")
        self.plot.setLabel("bottom", "time", units="s")
        self.plot.setYRange(-5, 180)
        self.plot.showGrid(x=True, y=True, alpha=0.3)
        self.plot.addLegend(offset=(10, 5))
        self.curve = self.plot.plot(pen=pg.mkPen("#1f77b4", width=2), name="elbow")
        self.upper_curve = self.plot.plot(pen=pg.mkPen("#8e44ad", width=2), name="upper arm raised")
        dash = QtCore.Qt.PenStyle.DashLine
        self.flex_line = pg.InfiniteLine(angle=0, pen=pg.mkPen("#d62728", style=dash))
        self.ext_line = pg.InfiniteLine(angle=0, pen=pg.mkPen("#2ca02c", style=dash))
        self.plot.addItem(self.flex_line)
        self.plot.addItem(self.ext_line)
        self.plot.setMinimumHeight(170)                    # keep it readable in a small window
        outer.addWidget(self.plot, stretch=2)

        self.targets_changed()

    def _set_banner(self, text: str, bg: str) -> None:
        self.banner.setText(text)
        self.banner.setStyleSheet(f"background: {bg}; color: white; font-size: 15px; "
                                  "font-weight: bold; padding: 8px; border-radius: 6px;")

    # ---------------------------------------------------------- buttons --
    def calibrate(self) -> None:
        """Take the current pose (arm straight) as 0 degrees."""
        a, b = self.latest["A"], self.latest["B"]
        if a is None or b is None:
            self._set_banner("Need data from BOTH sensors before calibrating.", "#c0392b")
            return
        self.tracker.calibrate(a.quat, b.quat)             # also resets the rep count
        self.history.clear()
        self.t_start = time.perf_counter()                 # plot time starts at 0 again
        self.last_event = None
        ref = " ".join(f"{v:.5f}" for v in self.tracker.reference)
        self.recorder.note(f"twin calibrate (arm down, straight): reference q_rel = {ref}")
        self.cal_status.setText("Elbow 0° and upper arm 0° set (arm down). "
                                "Optional: raise the straight arm to level and press 2.")

    def calibrate_level(self) -> None:
        """Second upper-arm point: straight arm raised forward to level = 90 deg."""
        a = self.latest["A"]
        if a is None or self.tracker.reference is None:
            self.cal_status.setText("Press 1 first (arm down, straight).")
            return
        if self.tracker.calibrate_upper_level(a.quat):
            self.cal_status.setText("Upper arm: down = 0°, level = 90°. Forward is +, backward is -.")
            self.recorder.note("twin calibrate upper arm level (90 deg)")
        else:
            self.cal_status.setText("Arm not raised enough. Raise it forward to level, then press 2.")

    def calibrate_elbow(self) -> None:
        """Re-zero only the elbow (the arm can be anywhere, elbow straight)."""
        a, b = self.latest["A"], self.latest["B"]
        if a is None or b is None:
            self._set_banner("Need data from BOTH sensors before calibrating.", "#c0392b")
            return
        if self.tracker.upper_gravity_ref is None:
            self.calibrate()                               # first time: do the full step 1
            return
        self.tracker.calibrate_elbow(a.quat, b.quat)
        self.last_event = None
        self.recorder.note("twin calibrate elbow straight (elbow only)")
        self.cal_status.setText("Elbow re-zeroed (0° = straight now). Upper arm calibration kept.")

    def toggle_recording(self) -> None:
        if self.recorder.active:
            path = self.recorder.stop()
            self.rec_btn.setText("● Record")
            self.rec_btn.setStyleSheet("font-weight: bold; padding: 6px;")
            self.label_edit.setEnabled(True)
            self.rec_status.setText(f"Saved {self.recorder.rows} rows to:\n{path}")
            return
        extra = [f"digital twin: A = upper arm, B = forearm, flexion target "
                 f"{self.tracker.flexion_target:.0f} deg, extension target "
                 f"{self.tracker.extension_target:.0f} deg"]
        if self.tracker.reference is not None:
            extra.append("twin reference q_rel = "
                         + " ".join(f"{v:.5f}" for v in self.tracker.reference))
        try:
            self.recorder.start(self.label_edit.text(), dict(self.source_text), extra)
        except OSError as exc:
            self.rec_status.setText(f"Could not create the file: {exc}")
            return
        self._rec_start = time.perf_counter()
        self.rec_btn.setText("■ Stop")
        self.rec_btn.setStyleSheet("font-weight: bold; padding: 6px; color: white; background: #c0392b;")
        self.label_edit.setEnabled(False)

    def reset_reps(self) -> None:
        self.tracker.reset_repetition_state()
        self.last_event = None
        self.recorder.note("twin reps reset")

    def targets_changed(self) -> None:
        self.tracker.flexion_target = float(self.flex_box.value())
        self.tracker.extension_target = float(self.ext_box.value())
        self.flex_line.setValue(self.tracker.flexion_target)
        self.ext_line.setValue(self.tracker.extension_target)

    # -------------------------------------------------------- GUI timer --
    def tick(self) -> None:
        # 1) Empty both queues. Each forearm (B) sample is paired with the
        #    newest upper-arm (A) sample, so the tracker runs at ~100 Hz.
        for name, reader in self.readers.items():
            while True:
                try:
                    kind, item = reader.queue.get_nowait()
                except queue.Empty:
                    break
                if kind == "sample" and item.quat is not None:
                    if self.recorder.active:
                        self.recorder.write(name, item)    # raw sample, like app.py
                    self.latest[name] = item
                    self.rates[name].tick(item.host_time)
                    if name == "B":
                        self._pair_and_update(item)
                elif kind == "info":
                    if item != "streaming":
                        self.info[name] = item
                elif kind == "error":
                    self.errors[name] = item
                    self.recorder.note(f"sensor {name} disconnected: {item}")
        self._reconnect_lost_sensors()

        # 2) Update the screen
        show_upper = self.upper_box.isChecked()
        self.twin.set_motion(self.angle, self.tracker.next_target, self.tracker.reps,
                             self.upper_angle if show_upper else None)
        self.upper_label.setText("Upper arm raised: --" if self.upper_angle is None
                                 else f"Upper arm raised: {self.upper_angle:.0f}° (90° = level)")
        self.upper_label.setVisible(show_upper)
        self.upper_curve.setVisible(show_upper)
        self.angle_label.setText("--" if self.angle is None else f"{self.angle:.0f}°")
        self.reps_label.setText(str(self.tracker.reps))
        if self.tracker.reference is None:
            self.next_label.setText("")
        elif self.tracker.next_target == "flexion":
            self.next_label.setText(f"Next: bend past {self.tracker.flexion_target:.0f}°")
        else:
            self.next_label.setText(f"Next: straighten below {self.tracker.extension_target:.0f}°")

        if self.errors:
            name = next(iter(self.errors))
            how = ("Check its cable. It reconnects by itself." if self.live
                   else "Check the cable, then restart.")
            self._set_banner(f"Sensor {name} ({ROLES[name]}) lost.\n{how}", "#c0392b")
        elif self.latest["A"] is None or self.latest["B"] is None:
            missing = [n for n in ROLES if self.latest[n] is None]
            self._set_banner("Waiting for sensor " + " and ".join(missing) + "...", "#7f8c8d")
        elif self.tracker.reference is None:
            self._set_banner("Let the arm hang straight down,\nhold still, then press 1.", "#e67e22")
        elif self.last_event == "flexion":
            self._set_banner("Good bend! Now straighten.", "#2980b9")
        elif self.last_event == "extension":
            self._set_banner(f"Rep {self.tracker.reps} done!", "#27ae60")
        else:
            self._set_banner("Calibrated. Start the curls.", "#27ae60")

        if self.history:
            t, ang, up = zip(*self.history)
            self.curve.setData(t, ang)
            self.upper_curve.setData(t, up)
            self.plot.setXRange(max(0.0, t[-1] - PLOT_SECONDS), max(PLOT_SECONDS, t[-1]), padding=0)

        lines = []
        for name, role in ROLES.items():
            lines.append(f"{name} ({role}): {self.source_text.get(name, '?')}\n"
                         f"   {self.info[name]} | {self.rates[name].hz:5.1f} Hz")
        self.status_label.setText("\n".join(lines))
        if self.recorder.active:
            secs = time.perf_counter() - self._rec_start
            self.rec_status.setText(f"● REC {secs:5.1f} s, {self.recorder.rows} rows\n"
                                    f"{os.path.basename(self.recorder.path)}")

    def _reconnect_lost_sensors(self) -> None:
        """Real sensors only: every 2 s, restart the reader of a sensor whose
        port failed, on the same port if it is back, or else on a newly
        found port that the other sensor is not using."""
        if not self.live or not self.errors:
            return
        now = time.perf_counter()
        if now - self._last_reconnect < RECONNECT_EVERY_S:
            return
        self._last_reconnect = now
        ports = find_ports()
        for name in list(self.errors):
            in_use = {self.source_text[n] for n in ROLES if n != name}
            old = self.source_text[name]
            free = [p for p in ports if p not in in_use]
            port = old if old in free else (free[0] if free else None)
            if port is None:
                continue                                   # not plugged back in yet
            self.readers[name].stop()
            reader = SensorReader(name, port, report_hz=REPORT_HZ)
            self.readers[name] = reader
            self.source_text[name] = port
            self.info[name] = "reconnecting..."
            del self.errors[name]
            reader.start()
            self.recorder.note(f"sensor {name} reconnected on {port}")

    def _pair_and_update(self, b: ImuSample) -> None:
        a = self.latest["A"]
        if a is None or abs(b.host_time - a.host_time) > MAX_PAIR_GAP_S:
            return                                         # no fresh upper-arm sample
        angle, event = self.tracker.update(a.quat, b.quat)
        if angle is None:                                  # not calibrated yet
            return
        self.angle = angle
        self.upper_angle = self.tracker.upper_arm_angle(a.quat)
        if event is not None:
            self.last_event = event
            extra = f", rep {self.tracker.reps} done" if event == "extension" else ""
            self.recorder.note(f"twin {event} at {angle:.1f} deg{extra}")
        self.history.append((b.host_time - self.t_start, angle, self.upper_angle))

    def closeEvent(self, event) -> None:
        if self.recorder.active:
            self.recorder.stop()
        for reader in self.readers.values():
            reader.stop()                                  # switches reporting off
        for reader in self.readers.values():
            reader.join(timeout=1.0)
        event.accept()


# ---------------------------------------------------------------------------

def main() -> int:
    ap = argparse.ArgumentParser(description="Live elbow digital twin from two IM948 sensors")
    ap.add_argument("--ports", nargs=2, metavar=("UPPER_ARM_A", "FOREARM_B"),
                    help="serial ports of sensor A and B (default: found automatically)")
    ap.add_argument("--demo", action="store_true", help="simulated sensors, no hardware")
    ap.add_argument("--replay", metavar="CSV", help="play back a recording that has sensors A and B")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed (default 1)")
    args = ap.parse_args()

    app = QtWidgets.QApplication(sys.argv)

    if args.demo:
        t0 = time.perf_counter()
        readers = {n: DemoReader(n, t0) for n in ROLES}
        sources = {n: "demo" for n in ROLES}
    elif args.replay:
        from replay import ReplayReader
        readers = {n: ReplayReader(n, args.replay, args.speed) for n in ROLES}
        sources = {n: "replay" for n in ROLES}
    else:
        ports = args.ports or find_ports()
        if len(ports) < 2:
            found = ", ".join(ports) if ports else "none"
            QtWidgets.QMessageBox.critical(
                None, "Sensors not found",
                "The digital twin needs TWO sensors plugged in.\n\n"
                f"USB serial ports found: {found}\n\n"
                "Plug in both USB adapters and start again, or give the ports:\n"
                "python3 twin_app.py --ports PORT_A PORT_B")
            return 1
        ports = list(ports)[:2]                            # A = lower port number
        readers = {n: SensorReader(n, p, report_hz=REPORT_HZ) for n, p in zip(ROLES, ports)}
        sources = dict(zip(ROLES, ports))

    win = TwinWindow(readers, sources, live=not (args.demo or args.replay))
    if args.replay:
        # Reuse the calibration saved at the top of the recording, if any
        from replay import read_header
        ref = read_header(args.replay).get("twin reference q_rel")
        if ref:
            win.tracker.reference = tuple(float(v) for v in ref.split()[:4])
    win.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
