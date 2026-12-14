#!/usr/bin/env python3
"""
app.py  -  Rehab Monitor: live dashboard, recording, processing, rep counter
============================================================================

Milestone 2: live plots for sensor A and B, Record button -> CSV.
Milestone 3: signal processing (see processing.py), with live controls:
  * "Calibrate gyro": hold the sensors still for 2 s; the average gyro
    reading (bias) is then subtracted. Also runs automatically on Connect.
  * "Tare (neutral)": put the limb in its neutral position and press it;
    the angle plot then shows degrees away from that position.
  * Cutoff slider: low-pass filter cutoff, 0.5-20 Hz (default 5 Hz).
  * "Show raw": thin faded lines = raw signal, bold lines = filtered.
Milestone 5: live rep monitor (panel on the right), using the RepCounter
tuned in Milestone 4 on the filtered angle of one sensor (A by default):
  * big rep count, and a coloured banner for the last rep:
    green = good, amber = PARTIAL (didn't lift high enough),
    red = RUSHED (too fast); live "lifting..." state during a rep
  * last rep details: top angle, range of motion (ROM), time up / down, average speed
  * set summary and a range-of-motion-per-rep bar chart with the fatigue trend
    (first reps vs last reps of the set)
  * "New set" button: sets the count back to 0
  * dashed lines on the angle plot show the start (40°) and finish (30°)
    thresholds; each finished rep is written into the CSV as a '#' line
  * --replay FILE.csv plays a recording back as if it were live
Milestone 6: digital twin panel (digital_twin.py), needs BOTH sensors:
  sensor A on the upper arm, sensor B on the forearm. The elbow angle is
  the rotation of B relative to A, q_rel = conj(q_A) * q_B, measured from
  the pose where "Calibrate twin (arm straight)" was pressed. The arm
  drawing, the angle and the twin's own rep count update live. Untick
  "Digital twin" to hide the panel.

Plots, one column per sensor, scrolling over the last N seconds:
    row 1  angle from neutral [deg]          (from the fused quaternion)
    row 2  angular rate X/Y/Z [deg/s]        (bias-corrected)
    row 3  acceleration X/Y/Z [m/s^2]        (includes gravity)

How it works (for the presentation)
-----------------------------------
Each sensor has its own background thread (imu_reader.SensorReader) that
reads the serial port and puts decoded samples on a queue. A GUI timer
runs ~30 times per second and (1) empties both queues, (2) writes every
RAW sample to the CSV if recording, (3) runs every sample through the
processing chain and into a ring buffer, (4) redraws. The CSV keeps raw
data so that Milestone 4 can re-process it offline with other settings;
calibration, tare and cutoff changes are written into it as '#' lines.

Run
---
    Double-click "Start Rehab Monitor.command", or:   python3 app.py
The app finds the sensors' USB ports by itself (CH340 adapters), connects,
and reconnects if a cable is unplugged and plugged back in. Sensor A = the
port with the lower number. To choose ports yourself:  python3 app.py --manual
Without sensors, replay a recording:  python3 app.py --replay recordings/curl_normal.csv
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time
from collections import deque
from typing import Dict, List, Optional

import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtWidgets

from imu_reader import ImuSample, RateMeter, SensorReader, find_ports
import processing as P
from processing import Rep, RepCounter, SensorProcessor, fatigue_trend
from recorder import CsvRecorder
from replay import ReplayReader, header_vec, read_header, sensors_in
from digital_twin import ArmTwin, ElbowMotionTracker

NONE = "(none)"
SENSOR_NAMES = ["A", "B"]
AXIS_COLORS = [(229, 72, 77), (48, 164, 108), (0, 144, 255)]     # X red, Y green, Z blue
ANGLE_COLOR = (255, 197, 61)
HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CUTOFF = 5.0
# Rep panel colours: banner background for each verdict
GOOD_BG, PARTIAL_BG, RUSHED_BG, IDLE_BG = "#2f9e5b", "#d99a00", "#d9443f", "#55595f"
BAR_GOOD, BAR_PARTIAL, BAR_RUSHED = (37, 125, 224), (217, 154, 0), (217, 68, 63)

# Columns of the plotting ring buffer
COL_T, COL_ANG_RAW, COL_ANG = 0, 1, 2
COL_GYR_RAW, COL_GYR, COL_ACC_RAW, COL_ACC = 3, 6, 9, 12


class SensorTrack:
    """Everything the GUI keeps for one sensor: reader thread, processing
    chain, the last N seconds of processed data, and statistics."""

    def __init__(self, name: str, port: str, report_hz: int, window_s: float,
                 cutoff_hz: float, reader=None) -> None:
        self.name = name
        self.port = port
        self.period_ms = 1000.0 / report_hz
        # A real serial reader, or a ReplayReader when playing back a CSV
        self.reader = reader or SensorReader(name, port, report_hz=report_hz)
        self.proc = SensorProcessor(fs=report_hz, cutoff_hz=cutoff_hz)
        if reader is None:
            self.proc.calibrator.start()      # auto-calibrate: keep still at connect
            self.proc.request_tare()          # provisional neutral = first sample
        # Milestone 5: every sensor counts reps on its own filtered angle;
        # the panel shows the sensor picked in "Count reps on".
        self.reps = RepCounter()              # thresholds tuned in Milestone 4
        self.buffer: deque = deque(maxlen=int(window_s * report_hz * 1.2))
        self.rate = RateMeter()
        self.info = "connecting..."
        self.error: Optional[str] = None
        self.n = 0
        self.gaps = 0
        self.last: Optional[ImuSample] = None

    def add(self, s: ImuSample) -> Optional[Rep]:
        """Process one sample. Returns a Rep on the sample that finishes one."""
        if self.last is not None and s.device_time_ms - self.last.device_time_ms > 1.5 * self.period_ms:
            self.gaps += 1                    # sensor clock jumped: missed sample
        self.last = s
        self.n += 1
        self.rate.tick(s.host_time)
        p = self.proc.process(s.device_time_ms, s.accel, s.gyro, s.quat)
        self.buffer.append((p.device_ms, p.angle_raw, p.angle,
                            *p.gyro_raw, *p.gyro, *p.accel_raw, *p.accel))
        # Rep counter: filtered angle, timed by the sensor's own clock
        return self.reps.update(p.device_ms / 1000.0, p.angle)

    def arrays(self):
        """(t, data): t in seconds relative to the newest sample."""
        if not self.buffer:
            return None, None
        data = np.asarray(self.buffer, dtype=float)
        return (data[:, COL_T] - data[-1, COL_T]) / 1000.0, data


def faded(rgb, alpha=90):
    return pg.mkPen((*rgb, alpha), width=1)


class Dashboard(QtWidgets.QMainWindow):

    def __init__(self, report_hz: int = 100, window_s: float = 10.0,
                 auto: bool = True) -> None:
        super().__init__()
        self.setWindowTitle("IM948 Rehab Monitor")
        self.resize(1500, 920)
        self.report_hz = report_hz
        self.window_s = window_s
        self.auto = auto                      # auto-detect + auto-connect sensors
        self._last_seen: List[str] = []
        self.cutoff = DEFAULT_CUTOFF
        self.tracks: Dict[str, SensorTrack] = {}
        self.replay: Optional[tuple] = None   # (path, speed) in replay mode
        self.rep_sensor = "A"                 # sensor shown in the rep panel
        self._shown_reps = -1                 # rep count the panel last drew
        self.recorder = CsvRecorder(os.path.join(HERE, "recordings"))
        # Milestone 6 digital twin: A = upper arm, B = forearm
        self.twin_tracker = ElbowMotionTracker()
        self.twin_latest: Dict[str, Optional[ImuSample]] = {"A": None, "B": None}
        self.twin_angle: Optional[float] = None
        self.twin_event: Optional[str] = None
        self._build_ui()
        self.rep_sensor_changed(self.rep_sensor)   # thresholds on sensor A's plot
        self.refresh_ports()

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(33)                  # ~30 redraws per second
        self._last_status = 0.0
        self._rec_start = 0.0

        # Auto mode: look for the sensors' USB ports every 1.5 s, connect
        # when they appear, and reconnect if a cable is unplugged and back.
        self.port_watch = QtCore.QTimer(self)
        self.port_watch.timeout.connect(self.watch_ports)
        if self.auto:
            self.port_watch.start(1500)
            self.watch_ports()

    # ------------------------------------------------------------ layout --
    def _build_ui(self) -> None:
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)

        # Row 1: ports + connect
        top = QtWidgets.QHBoxLayout()
        self.port_boxes: Dict[str, QtWidgets.QComboBox] = {}
        for name in SENSOR_NAMES:
            top.addWidget(QtWidgets.QLabel(f"Sensor {name}:"))
            box = QtWidgets.QComboBox()
            box.setMinimumWidth(230)
            self.port_boxes[name] = box
            top.addWidget(box)
        self.refresh_btn = QtWidgets.QPushButton("Refresh ports")
        self.refresh_btn.clicked.connect(self.refresh_ports)
        self.connect_btn = QtWidgets.QPushButton("Connect")
        self.connect_btn.clicked.connect(self.toggle_connection)
        top.addWidget(self.refresh_btn)
        top.addWidget(self.connect_btn)
        top.addStretch(1)
        root.addLayout(top)

        # Row 2: processing controls (Milestone 3)
        ctl = QtWidgets.QHBoxLayout()
        self.calib_btn = QtWidgets.QPushButton("Calibrate gyro (hold still 2 s)")
        self.calib_btn.clicked.connect(self.calibrate)
        self.tare_btn = QtWidgets.QPushButton("Tare (set neutral = 0°)")
        self.tare_btn.clicked.connect(self.tare)
        ctl.addWidget(self.calib_btn)
        ctl.addWidget(self.tare_btn)
        ctl.addSpacing(20)
        ctl.addWidget(QtWidgets.QLabel("Low-pass cutoff:"))
        self.cutoff_slider = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        self.cutoff_slider.setRange(1, 40)                 # x 0.5 Hz = 0.5 .. 20 Hz
        self.cutoff_slider.setValue(int(DEFAULT_CUTOFF * 2))
        self.cutoff_slider.setFixedWidth(220)
        self.cutoff_slider.valueChanged.connect(self.cutoff_changed)
        self.cutoff_slider.sliderReleased.connect(self.cutoff_released)
        ctl.addWidget(self.cutoff_slider)
        self.cutoff_label = QtWidgets.QLabel(f"{DEFAULT_CUTOFF:.1f} Hz")
        self.cutoff_label.setMinimumWidth(60)
        ctl.addWidget(self.cutoff_label)
        self.raw_check = QtWidgets.QCheckBox("Show raw")
        self.raw_check.setChecked(True)
        self.raw_check.toggled.connect(self.raw_toggled)
        ctl.addWidget(self.raw_check)
        self.twin_check = QtWidgets.QCheckBox("Digital twin")
        self.twin_check.setChecked(True)
        ctl.addWidget(self.twin_check)
        ctl.addStretch(1)
        root.addLayout(ctl)
        self._set_controls_enabled(False)

        # Row 3: status per sensor
        self.status_labels: Dict[str, QtWidgets.QLabel] = {}
        status_row = QtWidgets.QHBoxLayout()
        for name in SENSOR_NAMES:
            lab = QtWidgets.QLabel(f"Sensor {name}: not connected")
            lab.setStyleSheet("font-family: Menlo, monospace;")
            lab.setWordWrap(True)
            self.status_labels[name] = lab
            status_row.addWidget(lab, 1)
        root.addLayout(status_row)

        # Plots: 3 rows x 2 columns. Each row has faded raw + bold filtered.
        pg.setConfigOptions(antialias=True)
        self.plot_area = pg.GraphicsLayoutWidget()
        middle = QtWidgets.QHBoxLayout()
        middle.addWidget(self.plot_area, 1)
        self.twin_panel = self._build_twin_panel()
        self.twin_check.toggled.connect(self.twin_panel.setVisible)
        middle.addWidget(self.twin_panel)
        middle.addWidget(self._build_rep_panel())
        root.addLayout(middle, 1)
        self.threshold_lines: Dict[str, list] = {}
        self.raw_curves: Dict[str, list] = {}
        self.filt_curves: Dict[str, list] = {}
        for col, name in enumerate(SENSOR_NAMES):
            raw, filt = [], []
            rows = [("Angle from neutral", "deg"),
                    ("Angular rate (bias-corrected)", "deg/s"),
                    ("Acceleration", "m/s²")]
            first = None
            for row, (title, unit) in enumerate(rows):
                p = self.plot_area.addPlot(row=row, col=col, title=f"Sensor {name}: {title}")
                p.setLabel("left", unit)
                p.setLabel("bottom", "time", units="s")
                p.showGrid(x=True, y=True, alpha=0.3)
                p.setXRange(-self.window_s, 0, padding=0)
                p.addLegend(offset=(5, 5))
                if first is None:
                    first = p
                else:
                    p.setXLink(first)
                if row == 0:
                    raw.append([p.plot(pen=faded((200, 200, 200), 120), name="raw")])
                    filt.append([p.plot(pen=pg.mkPen(ANGLE_COLOR, width=2.5), name="filtered")])
                    # Rep thresholds (hysteresis): start above, finish below
                    # (one label, above the upper line, so the two don't overlap)
                    lines = []
                    for y, txt in ((P.REP_UPPER_DEG, f"rep: start > {P.REP_UPPER_DEG:g}°, "
                                                     f"finish < {P.REP_LOWER_DEG:g}°"),
                                   (P.REP_LOWER_DEG, None)):
                        ln = pg.InfiniteLine(pos=y, angle=0, pen=pg.mkPen((150, 150, 150), width=1,
                                             style=QtCore.Qt.PenStyle.DashLine), label=txt,
                                             labelOpts={"position": 0.02, "color": (170, 170, 170),
                                                        "anchors": [(0, 1), (0, 1)]})
                        p.addItem(ln)
                        lines.append(ln)
                    self.threshold_lines[name] = lines
                else:
                    labels = ["gx", "gy", "gz"] if row == 1 else ["ax", "ay", "az"]
                    raw.append([p.plot(pen=faded(c)) for c in AXIS_COLORS])
                    filt.append([p.plot(pen=pg.mkPen(c, width=2), name=lab)
                                 for c, lab in zip(AXIS_COLORS, labels)])
            self.raw_curves[name] = raw
            self.filt_curves[name] = filt

        # Row 4: recording
        bottom = QtWidgets.QHBoxLayout()
        bottom.addWidget(QtWidgets.QLabel("Label:"))
        self.label_edit = QtWidgets.QLineEdit("test")
        self.label_edit.setMaximumWidth(250)
        bottom.addWidget(self.label_edit)
        self.record_btn = QtWidgets.QPushButton("Record")
        self.record_btn.setEnabled(False)
        self.record_btn.clicked.connect(self.toggle_recording)
        bottom.addWidget(self.record_btn)
        self.record_status = QtWidgets.QLabel("Not recording")
        bottom.addWidget(self.record_status, 1)
        root.addLayout(bottom)

    def _build_twin_panel(self) -> QtWidgets.QWidget:
        """Milestone 6: the arm digital twin, between the plots and the rep panel."""
        panel = QtWidgets.QFrame()
        panel.setFixedWidth(330)
        panel.setFrameShape(QtWidgets.QFrame.Shape.StyledPanel)
        lay = QtWidgets.QVBoxLayout(panel)
        title = QtWidgets.QLabel("Digital twin (A = upper arm, B = forearm)")
        title.setStyleSheet("font-size: 15px; font-weight: bold;")
        lay.addWidget(title)
        self.twin = ArmTwin()
        self.twin.setMinimumHeight(320)
        self.twin.setMaximumHeight(16777215)               # let it grow
        lay.addWidget(self.twin, 1)
        self.twin_angle_label = QtWidgets.QLabel("Elbow --")
        self.twin_angle_label.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        self.twin_angle_label.setStyleSheet("font-size: 40px; font-weight: bold;")
        lay.addWidget(self.twin_angle_label)
        self.twin_info = QtWidgets.QLabel("Needs both sensors.")
        self.twin_info.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        self.twin_info.setWordWrap(True)
        self.twin_info.setStyleSheet("font-size: 14px;")
        lay.addWidget(self.twin_info)
        self.twin_cal_btn = QtWidgets.QPushButton("Calibrate twin (arm straight)")
        self.twin_cal_btn.setStyleSheet("font-size: 14px; padding: 6px;")
        self.twin_cal_btn.clicked.connect(self.calibrate_twin)
        lay.addWidget(self.twin_cal_btn)
        reset = QtWidgets.QPushButton("Reset twin reps")
        reset.clicked.connect(self.reset_twin_reps)
        lay.addWidget(reset)
        return panel

    def _build_rep_panel(self) -> QtWidgets.QWidget:
        """Milestone 5: the live rep monitor on the right of the plots."""
        panel = QtWidgets.QFrame()
        panel.setFixedWidth(330)
        panel.setFrameShape(QtWidgets.QFrame.Shape.StyledPanel)
        lay = QtWidgets.QVBoxLayout(panel)

        head = QtWidgets.QHBoxLayout()
        title = QtWidgets.QLabel("Rep counter")
        title.setStyleSheet("font-size: 16px; font-weight: bold;")
        head.addWidget(title)
        head.addStretch(1)
        head.addWidget(QtWidgets.QLabel("Count reps on:"))
        self.rep_sensor_box = QtWidgets.QComboBox()
        self.rep_sensor_box.addItems(SENSOR_NAMES)
        self.rep_sensor_box.currentTextChanged.connect(self.rep_sensor_changed)
        head.addWidget(self.rep_sensor_box)
        lay.addLayout(head)

        # The big number
        self.count_label = QtWidgets.QLabel("0")
        self.count_label.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        self.count_label.setStyleSheet("font-size: 84px; font-weight: bold;")
        lay.addWidget(self.count_label)
        self.phase_label = QtWidgets.QLabel("waiting for sensor")
        self.phase_label.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        self.phase_label.setStyleSheet("font-size: 14px; color: #999;")
        lay.addWidget(self.phase_label)

        # Verdict banner for the last rep (colour = good / partial / rushed)
        self.banner = QtWidgets.QLabel("Start your set")
        self.banner.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        self.banner.setWordWrap(True)
        self.banner.setMinimumHeight(64)
        self._set_banner("Start your set", IDLE_BG)
        lay.addWidget(self.banner)

        # Last rep details + set summary (monospace so the numbers line up)
        mono = "font-family: Menlo, monospace; font-size: 13px;"
        self.last_rep_label = QtWidgets.QLabel()
        self.last_rep_label.setStyleSheet(mono)
        lay.addWidget(self.last_rep_label)
        self.summary_label = QtWidgets.QLabel()
        self.summary_label.setStyleSheet(mono)
        self.summary_label.setWordWrap(True)
        lay.addWidget(self.summary_label)

        # ROM of every rep in the set: a shrinking bar height = fatigue
        self.rom_plot = pg.PlotWidget(title="Range of motion per rep")
        self.rom_plot.setLabel("left", "Range of motion", units="°")
        self.rom_plot.setLabel("bottom", "rep")
        self.rom_plot.setMouseEnabled(False, False)
        self.rom_plot.showGrid(y=True, alpha=0.3)
        self.rom_plot.setMinimumHeight(170)
        self.rom_bars = pg.BarGraphItem(x=[], height=[], width=0.7)
        self.rom_plot.addItem(self.rom_bars)
        lay.addWidget(self.rom_plot, 1)
        self.fatigue_label = QtWidgets.QLabel()
        self.fatigue_label.setWordWrap(True)
        self.fatigue_label.setStyleSheet("font-size: 13px;")
        lay.addWidget(self.fatigue_label)

        self.new_set_btn = QtWidgets.QPushButton("New set (reset count)")
        self.new_set_btn.setMinimumHeight(36)
        self.new_set_btn.clicked.connect(self.new_set)
        lay.addWidget(self.new_set_btn)
        self._draw_rep_panel()
        return panel

    def _set_banner(self, text: str, bg: str) -> None:
        self.banner.setText(text)
        self.banner.setStyleSheet(f"background: {bg}; color: white; font-size: 20px;"
                                  "font-weight: bold; border-radius: 8px; padding: 8px;")

    def _set_controls_enabled(self, on: bool) -> None:
        self.calib_btn.setEnabled(on)
        self.tare_btn.setEnabled(on)

    def _sync_controls(self) -> None:
        """Make the buttons match reality: if any sensor is connected, show
        Disconnect and enable Calibrate/Tare/Record; otherwise the opposite.
        (Single source of truth = self.tracks, checked twice per second.)"""
        connected = bool(self.tracks)
        if self.replay:                       # replay: Disconnect would end it for good
            self.connect_btn.setEnabled(False)
        self.connect_btn.setText("Disconnect" if connected else "Connect")
        self._set_controls_enabled(connected)
        self.record_btn.setEnabled(connected)
        self.refresh_btn.setEnabled(not connected)
        for box in self.port_boxes.values():
            box.setEnabled(not connected)

    # ------------------------------------------------------ connections --
    def refresh_ports(self) -> None:
        ports = find_ports()
        for i, name in enumerate(SENSOR_NAMES):
            box = self.port_boxes[name]
            current = box.currentText()
            box.clear()
            box.addItems(([NONE] if name != "A" else []) + ports + ([NONE] if name == "A" else []))
            if current and box.findText(current) >= 0:
                box.setCurrentText(current)
            elif i < len(ports):
                box.setCurrentText(ports[i])           # A = 1st port, B = 2nd
            else:
                box.setCurrentText(NONE)

    def set_ports(self, ports: List[str]) -> None:
        for name, port in zip(SENSOR_NAMES, ports):
            box = self.port_boxes[name]
            if box.findText(port) < 0:
                box.addItem(port)
            box.setCurrentText(port)

    def toggle_connection(self) -> None:
        if self.tracks:
            self.auto = False                 # user chose to disconnect: stop auto-connecting
            self.disconnect_all()
        else:
            self.connect_all()

    def watch_ports(self) -> None:
        """Auto mode, every 1.5 s: drop sensors whose cable was unplugged,
        and connect sensors whose port appeared. A port must be seen on two
        checks in a row (~1.5 s) so that two cables plugged in one after the
        other are both found before connecting."""
        if not self.auto:
            return
        # 1) Forget sensors whose port failed (cable unplugged)
        for name, track in list(self.tracks.items()):
            if track.error:
                self.recorder.note(f"sensor {name} disconnected: {track.error}")
                track.reader.stop()
                del self.tracks[name]
                self.status_labels[name].setText(f"Sensor {name}: unplugged, waiting for it...")
        if not self.tracks and self.connect_btn.text() == "Disconnect":
            self.disconnect_all()

        # 2) Connect newly found ports
        ports = find_ports()
        stable = [p for p in ports if p in self._last_seen]
        self._last_seen = ports
        in_use = {t.port for t in self.tracks.values()}
        free = [p for p in stable if p not in in_use]
        missing = [n for n in SENSOR_NAMES if n not in self.tracks]
        if not ports and not self.tracks:
            for name in SENSOR_NAMES:
                self.status_labels[name].setText(
                    f"Sensor {name}: waiting... plug in the IM948 USB cable")
            return
        if not free or not missing:
            return
        if not self.tracks:                   # first connection: A = first port, B = second
            self.refresh_ports()
            self.set_ports(free[:2] + [NONE] * (2 - len(free[:2])))
            self.connect_all()
        else:                                 # one already running: add the other
            for name, port in zip(missing, free):
                self.port_boxes[name].addItem(port)
                self.port_boxes[name].setCurrentText(port)
                self._start_track(name, port)

    def _start_track(self, name: str, port: str) -> None:
        track = SensorTrack(name, port, self.report_hz, self.window_s, self.cutoff)
        self.tracks[name] = track
        track.reader.start()
        self.recorder.note(f"sensor {name} connected on {port}")

    def start_replay(self, path: str, speed: float = 1.0) -> None:
        """Play a recorded CSV back through the whole app, as if live.
        The neutral (tare) and gyro bias saved in the file are reused, so
        the angle is the same one the user saw while recording."""
        self.auto = False
        self.replay = (path, speed)
        header = read_header(path)
        for name in sensors_in(path):
            if name not in SENSOR_NAMES:
                continue
            reader = ReplayReader(name, path, speed)
            track = SensorTrack(name, "replay", self.report_hz, self.window_s,
                                self.cutoff, reader=reader)
            tare = header_vec(header, f"tare {name} gravity direction")
            if tare is not None:
                track.proc.tare.reference = tare
            else:
                track.proc.request_tare()     # older file: first sample = neutral
            bias = header_vec(header, f"gyro bias {name}")
            if bias is not None:
                track.proc.calibrator.bias = bias
                track.proc.calibrator.message = "bias from file"
            self.tracks[name] = track
            box = self.port_boxes[name]
            box.addItem(f"replay: {os.path.basename(path)}")
            box.setCurrentIndex(box.count() - 1)
            reader.start()
        # Twin: reuse a calibration saved at the top of the file (twin_app.py recordings)
        ref = header.get("twin reference q_rel")
        if ref:
            self.twin_tracker.reference = tuple(float(v) for v in ref.split()[:4])
        self._sync_controls()

    def connect_all(self) -> None:
        chosen = {n: self.port_boxes[n].currentText() for n in SENSOR_NAMES}
        chosen = {n: p for n, p in chosen.items() if p and p != NONE}
        if not chosen:
            self.record_status.setText("Pick at least one port.")
            return
        if len(set(chosen.values())) < len(chosen):
            self.record_status.setText("Sensor A and B must use different ports.")
            return
        for name, port in chosen.items():
            self._start_track(name, port)
        self.connect_btn.setText("Disconnect")
        self.record_btn.setEnabled(True)
        self._set_controls_enabled(True)
        for box in self.port_boxes.values():
            box.setEnabled(False)
        self.refresh_btn.setEnabled(False)

    def disconnect_all(self) -> None:
        if self.recorder.active:
            self.toggle_recording()
        for track in self.tracks.values():
            track.reader.stop()
        for track in self.tracks.values():
            track.reader.join(timeout=1.0)
        self.tracks.clear()
        self.connect_btn.setText("Connect")
        self.record_btn.setEnabled(False)
        self._set_controls_enabled(False)
        for box in self.port_boxes.values():
            box.setEnabled(True)
        self.refresh_btn.setEnabled(True)
        for name in SENSOR_NAMES:
            self.status_labels[name].setText(f"Sensor {name}: not connected")

    # ------------------------------------------------- processing (M3) --
    def calibrate(self) -> None:
        for track in self.tracks.values():
            track.proc.calibrator.start()

    def tare(self) -> None:
        for name, track in self.tracks.items():
            track.proc.request_tare()
            self.recorder.note(f"tare {name}")

    def cutoff_changed(self, value: int) -> None:
        self.cutoff = value / 2.0
        self.cutoff_label.setText(f"{self.cutoff:.1f} Hz")
        for track in self.tracks.values():
            track.proc.set_cutoff(self.cutoff)
        if not self.cutoff_slider.isSliderDown():
            self.recorder.note(f"cutoff {self.cutoff:.1f} Hz")

    def cutoff_released(self) -> None:
        self.recorder.note(f"cutoff {self.cutoff:.1f} Hz")

    # ------------------------------------------------- rep monitor (M5) --
    def new_set(self) -> None:
        """Start a new set: rep count back to 0 for every sensor."""
        for name, track in self.tracks.items():
            track.reps.reset()
        self.recorder.note("new set (rep count reset)")
        self._draw_rep_panel()

    def rep_sensor_changed(self, name: str) -> None:
        self.rep_sensor = name
        for sensor, lines in self.threshold_lines.items():
            for ln in lines:                  # thresholds only on that sensor's plot
                ln.setVisible(sensor == name)
        self._draw_rep_panel()

    def _rep_finished(self, name: str, r: Rep) -> None:
        """Called for every finished rep: log it in the CSV, update panel."""
        flags = [f for f, on in (("PARTIAL", r.partial), ("RUSHED", r.rushed)) if on]
        self.recorder.note(
            f"rep {name} {r.number}: top {r.peak_deg:.1f} deg, ROM {r.rom_deg:.1f} deg, "
            f"up {r.up_s:.2f} s, down {r.down_s:.2f} s, speed {r.speed_dps:.0f} deg/s, "
            f"{', '.join(flags) or 'ok'}")
        if name == self.rep_sensor:
            self._draw_rep_panel()

    def _draw_rep_panel(self) -> None:
        """Redraw count, banner, last rep, summary, ROM bars and fatigue."""
        track = self.tracks.get(self.rep_sensor)
        reps = track.reps.reps if track else []
        self.count_label.setText(str(len(reps)))

        # Banner: verdict on the LAST rep, stays until the next rep
        if not reps:
            self._set_banner("Start your set", IDLE_BG)
        else:
            r = reps[-1]
            if r.partial and r.rushed:
                self._set_banner("PARTIAL + RUSHED\nlift higher, slow down", RUSHED_BG)
            elif r.partial:
                self._set_banner(f"PARTIAL rep\nlift higher (top {r.peak_deg:.0f}°)", PARTIAL_BG)
            elif r.rushed:
                self._set_banner(f"RUSHED rep\nslow down ({r.duration_s:.1f} s)", RUSHED_BG)
            else:
                self._set_banner("Good rep ✓", GOOD_BG)

        if reps:
            r = reps[-1]
            self.last_rep_label.setText(
                f"Last rep #{r.number}\n"
                f"  top angle        {r.peak_deg:6.1f}°\n"
                f"  range of motion  {r.rom_deg:6.1f}°\n"
                f"  up / down        {r.up_s:4.2f} s / {r.down_s:4.2f} s\n"
                f"  rep time         {r.duration_s:6.2f} s\n"
                f"  speed            {r.speed_dps:6.0f}°/s")
            mean = lambda xs: sum(xs) / len(xs)
            self.summary_label.setText(
                f"This set: {len(reps)} reps, {sum(x.partial for x in reps)} partial, "
                f"{sum(x.rushed for x in reps)} rushed\n"
                f"  mean range of motion {mean([x.rom_deg for x in reps]):.0f}°, "
                f"mean rep time {mean([x.duration_s for x in reps]):.2f} s")
        else:
            self.last_rep_label.setText("Last rep: none yet\n\n\n\n\n")
            self.summary_label.setText(
                f"A rep counts when the angle rises above {P.REP_UPPER_DEG:g}° "
                f"and falls back below {P.REP_LOWER_DEG:g}°.")

        # ROM per rep, coloured by verdict
        colour = lambda r: BAR_RUSHED if r.rushed else BAR_PARTIAL if r.partial else BAR_GOOD
        # (one bar per rep; with no reps, pyqtgraph needs brushes=None)
        self.rom_bars.setOpts(x=[r.number for r in reps], height=[r.rom_deg for r in reps],
                              width=0.7, pen=pg.mkPen(None),
                              brushes=[pg.mkBrush(colour(r)) for r in reps] or None)
        self.rom_plot.setXRange(0.4, max(10, len(reps)) + 0.6, padding=0)
        self.rom_plot.setYRange(0, max([120.0] + [r.rom_deg + 10 for r in reps]), padding=0)

        # Fatigue trend: first reps vs last reps of this set
        ft = fatigue_trend(reps)
        if ft is None:
            self.fatigue_label.setText(
                f"Fatigue trend: after {P.FATIGUE_MIN_REPS} reps ({len(reps)} so far)")
            self.fatigue_label.setStyleSheet("font-size: 13px; color: #999;")
        else:
            text = (f"First {ft.k} → last {ft.k} reps:<br>"
                    f"Range of motion {ft.rom_first:.0f}° → {ft.rom_last:.0f}° ({ft.rom_change_pct:+.0f}%), "
                    f"lift {ft.up_first:.2f} → {ft.up_last:.2f} s ({ft.up_change_pct:+.0f}%)<br>")
            if ft.warning:
                text += f"<b style='color:{RUSHED_BG}'>Possible fatigue: {ft.warning}</b>"
            else:
                text += f"<b style='color:{GOOD_BG}'>No sign of fatigue</b>"
            self.fatigue_label.setText(text)
            self.fatigue_label.setStyleSheet("font-size: 13px;")
        self._shown_reps = len(reps)

    def _update_phase(self) -> None:
        """Small line under the count: what the limb is doing right now."""
        track = self.tracks.get(self.rep_sensor)
        if track is None:
            text = f"sensor {self.rep_sensor} not connected"
        elif not track.buffer or math.isnan(track.buffer[-1][COL_ANG]):
            text = "waiting for data..."
        elif track.reps.state == "up":
            text = f"lifting... top so far {track.reps.max_deg:.0f}°"
        else:
            text = f"at rest, {track.buffer[-1][COL_ANG]:.0f}° from neutral"
        self.phase_label.setText(text)

    def raw_toggled(self, on: bool) -> None:
        for name in SENSOR_NAMES:
            for row in self.raw_curves[name]:
                for c in row:
                    c.setVisible(on)

    # -------------------------------------------------- digital twin (M6) --
    def calibrate_twin(self) -> None:
        """Take the current pose (arm straight) as elbow = 0 degrees."""
        a, b = self.twin_latest["A"], self.twin_latest["B"]
        if a is None or b is None:
            self.twin_info.setText("Need data from BOTH sensors first.")
            return
        self.twin_tracker.calibrate(a.quat, b.quat)        # also resets the twin's reps
        self.twin_event = None
        ref = " ".join(f"{v:.5f}" for v in self.twin_tracker.reference)
        self.recorder.note(f"twin calibrate (arm straight): reference q_rel = {ref}")

    def reset_twin_reps(self) -> None:
        self.twin_tracker.reset_repetition_state()
        self.twin_event = None
        self.recorder.note("twin reps reset")

    def _twin_sample(self, name: str, s: ImuSample) -> None:
        """Pair each forearm (B) sample with the newest upper-arm (A) sample
        (at most 50 ms apart) and update the elbow tracker."""
        if s.quat is None:
            return
        self.twin_latest[name] = s
        a = self.twin_latest["A"]
        if name != "B" or a is None or abs(s.host_time - a.host_time) > 0.05:
            return
        angle, event = self.twin_tracker.update(a.quat, s.quat)
        if angle is None:                                  # not calibrated yet
            return
        self.twin_angle = angle
        if event is not None:
            self.twin_event = event
            extra = f", rep {self.twin_tracker.reps} done" if event == "extension" else ""
            self.recorder.note(f"twin {event} at {angle:.1f} deg{extra}")

    def _draw_twin(self) -> None:
        tr = self.twin_tracker
        both = "A" in self.tracks and "B" in self.tracks
        if tr.reference is None:
            self.twin.set_motion(None, tr.next_target, tr.reps)
            self.twin_angle_label.setText("Elbow --")
            self.twin_info.setText("Straighten the arm, hold still,\nthen press Calibrate twin."
                                   if both else "Needs both sensors (A upper arm, B forearm).")
            return
        self.twin.set_motion(self.twin_angle, tr.next_target, tr.reps)
        self.twin_angle_label.setText("Elbow --" if self.twin_angle is None
                                      else f"Elbow {self.twin_angle:.0f}°")
        nxt = (f"bend past {tr.flexion_target:.0f}°" if tr.next_target == "flexion"
               else f"straighten below {tr.extension_target:.0f}°")
        self.twin_info.setText(f"Twin reps: {tr.reps}   |   next: {nxt}")

    # -------------------------------------------------------- recording --
    def toggle_recording(self) -> None:
        if self.recorder.active:
            path = self.recorder.stop()
            self.record_status.setText(f"Saved {self.recorder.rows} rows to {path}")
            self.record_btn.setText("Record")
            self.label_edit.setEnabled(True)
        else:
            ports = {n: t.port for n, t in self.tracks.items()}
            extra = [f"low-pass cutoff {self.cutoff:.1f} Hz (2nd-order Butterworth)"]
            for n, t in self.tracks.items():
                extra.append("gyro bias {} = {:+.3f} {:+.3f} {:+.3f} dps".format(n, *t.proc.calibrator.bias))
                ref = t.proc.tare.reference
                if ref is not None:
                    extra.append("tare {} gravity direction = {:.4f} {:.4f} {:.4f}".format(n, *ref))
            tr = self.twin_tracker
            if tr.reference is not None:                   # twin calibration, so the file can be re-analysed
                extra.append("twin reference q_rel = " + " ".join(f"{v:.5f}" for v in tr.reference))
                extra.append(f"twin targets: flexion {tr.flexion_target:.0f} deg, "
                             f"extension {tr.extension_target:.0f} deg; twin reps so far {tr.reps}")
            path = self.recorder.start(self.label_edit.text(), ports, extra)
            self.record_btn.setText("Stop")
            self.label_edit.setEnabled(False)
            self._rec_start = time.perf_counter()
            self.record_status.setText(f"Recording to {path}")

    # --------------------------------------------------- the GUI timer --
    def tick(self) -> None:
        # 1) Empty every queue: record raw, process and buffer ALL samples
        for name, track in list(self.tracks.items()):
            q = track.reader.queue
            while True:
                try:
                    kind, item = q.get_nowait()
                except Exception:
                    break
                if kind == "sample":
                    was_calibrating = track.proc.calibrator.running
                    finished = track.add(item)
                    self._twin_sample(name, item)          # Milestone 6 digital twin
                    if finished is not None:
                        self._rep_finished(name, finished)
                    if was_calibrating and not track.proc.calibrator.running:
                        self.recorder.note(f"calibration {name}: {track.proc.calibrator.message}")
                    if self.recorder.active:
                        self.recorder.write(name, item)
                elif kind == "info":
                    track.info = item if item != "streaming" else track.info
                else:                                    # "error"
                    track.error = item

        # 2) Redraw curves
        for name, track in self.tracks.items():
            t, d = track.arrays()
            if t is None:
                continue
            raw, filt = self.raw_curves[name], self.filt_curves[name]
            raw[0][0].setData(t, d[:, COL_ANG_RAW])
            filt[0][0].setData(t, d[:, COL_ANG])
            for axis in range(3):
                raw[1][axis].setData(t, d[:, COL_GYR_RAW + axis])
                filt[1][axis].setData(t, d[:, COL_GYR + axis])
                raw[2][axis].setData(t, d[:, COL_ACC_RAW + axis])
                filt[2][axis].setData(t, d[:, COL_ACC + axis])

        # 3) Rep panel: live phase every tick; full redraw if the shown
        #    sensor changed (connected/unplugged) or its count changed
        track = self.tracks.get(self.rep_sensor)
        if (track.reps.count if track else -1) != self._shown_reps:
            self._draw_rep_panel()
        self._update_phase()
        if self.twin_panel.isVisible():
            self._draw_twin()

        # 4) Status text, twice per second
        now = time.perf_counter()
        if now - self._last_status > 0.5:
            self._last_status = now
            self._sync_controls()
            for name in SENSOR_NAMES:
                track = self.tracks.get(name)
                if track is None:
                    continue
                if track.error:
                    text = f"Sensor {name}: ERROR {track.error}"
                else:
                    cal = track.proc.calibrator
                    cal_text = (f"calibrating {cal.progress * 100:3.0f}% - hold still"
                                if cal.running else cal.message)
                    angle = track.buffer[-1][COL_ANG] if track.buffer else float("nan")
                    angle_text = f"{angle:5.1f}°" if not math.isnan(angle) else "--"
                    text = (f"Sensor {name}: {track.info} | {track.rate.hz:5.1f} Hz | "
                            f"gaps {track.gaps}\n  angle {angle_text} | gyro {cal_text}")
                self.status_labels[name].setText(text)
            if self.recorder.active:
                secs = now - self._rec_start
                self.record_status.setText(
                    f"● REC {secs:5.1f} s, {self.recorder.rows} rows -> {self.recorder.path}")

    def closeEvent(self, event) -> None:
        self.disconnect_all()
        event.accept()


def main() -> None:
    ap = argparse.ArgumentParser(description="IM948 rehab monitor dashboard")
    ap.add_argument("--ports", nargs="+", metavar="PORT",
                    help="use these ports instead of auto-detecting (A, then B)")
    ap.add_argument("--connect", action="store_true", help="with --ports: connect at start-up")
    ap.add_argument("--manual", action="store_true",
                    help="don't auto-detect/connect; pick ports and press Connect yourself")
    ap.add_argument("--hz", type=int, default=100, help="sensor report rate (default 100)")
    ap.add_argument("--window", type=float, default=10.0, help="seconds shown in plots")
    ap.add_argument("--replay", metavar="CSV",
                    help="no sensors: play this recording back as if it were live")
    ap.add_argument("--speed", type=float, default=1.0,
                    help="with --replay: playback speed (2 = twice as fast)")
    args = ap.parse_args()

    app = QtWidgets.QApplication(sys.argv)
    # Default: find the sensors' USB ports by themselves and connect to them
    win = Dashboard(report_hz=args.hz, window_s=args.window,
                    auto=not (args.manual or args.ports or args.replay))
    if args.replay:
        win.start_replay(args.replay, args.speed)
    if args.ports:
        win.set_ports(args.ports[:2])
    if args.connect:
        win.connect_all()
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
