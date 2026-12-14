#!/usr/bin/env python3
"""
dual_imu_test.py  -  read TWO IM948 sensors at once (step before Milestone 2)
=============================================================================

Each sensor gets its own background thread. The thread opens the port, sends
the start-up commands (0x10 status, 0x12 parameters, 0x03 wake, 0x19 report
on), then reads bytes, decodes them, and puts the samples on a queue.

The main thread never touches the serial ports. It only takes samples off
the queues, measures each sensor's rate, and prints both sensors side by
side. This "reader thread + queue" pattern is the same one the Milestone 2
dashboard will use: the GUI cannot freeze because of a slow serial port,
and no samples are lost while the screen is busy drawing.

The protocol code (packets, parser, commands) is imported unchanged from
imu_connection_test.py, which must be in the same folder.

Usage
-----
    python3 dual_imu_test.py --ports /dev/cu.usbserial-1130 /dev/cu.usbserial-1140

Ctrl-C stops both sensors and prints a summary per sensor.
"""

from __future__ import annotations

import argparse
import queue
import threading
import time
from typing import List, Optional

import serial

# Reuse the protocol layer from Milestone 1 (same folder)
from imu_connection_test import (
    CMD_GET_STATUS, CMD_REPORT_OFF, CMD_REPORT_ON, CMD_WAKE, REPORT_TAG,
    ImuSample, Im948Parser, RateMeter, cmd_set_params, decode_status,
)


class SensorReader(threading.Thread):
    """Background thread that owns one serial port.

    Puts ("sample", ImuSample) and ("info", text) messages on `self.out`.
    """

    def __init__(self, name: str, port: str, baud: int, report_hz: int) -> None:
        super().__init__(daemon=True)
        self.name, self.port, self.baud, self.report_hz = name, port, baud, report_hz
        self.out: "queue.Queue[tuple]" = queue.Queue()
        self.stop_event = threading.Event()
        self.parser = Im948Parser()
        self.error: Optional[str] = None

    def _send(self, ser: serial.Serial, packet: bytes, label: str) -> None:
        ser.write(packet)
        time.sleep(0.2)                         # vendor demo waits 0.2 s per command
        self.parser.feed(ser.read(ser.in_waiting))   # start-up data is discarded
        for tag, body in self.parser.replies:
            if tag == 0x10:
                st = decode_status(body)
                self.out.put(("info", f"{st.get('model', '?')} firmware {st.get('firmware', '?')}"))
            else:
                self.out.put(("info", f"{label}: OK (0x{tag:02X})"))
        self.parser.replies.clear()

    def run(self) -> None:
        try:
            with serial.Serial(self.port, self.baud, timeout=0.1) as ser:
                ser.reset_input_buffer()
                self._send(ser, CMD_GET_STATUS, "status")
                self._send(ser, cmd_set_params(self.report_hz), "set parameters")
                self._send(ser, CMD_WAKE, "wake")
                self._send(ser, CMD_REPORT_ON, "reporting on")
                while not self.stop_event.is_set():
                    for s in self.parser.feed(ser.read(ser.in_waiting or 1)):
                        self.out.put(("sample", s))
                    self.parser.replies.clear()
                ser.write(CMD_REPORT_OFF)       # leave the sensor quiet
        except serial.SerialException as exc:
            self.error = str(exc)
            self.out.put(("info", f"SERIAL ERROR: {exc}"))


class SensorStats:
    """What the main thread tracks per sensor."""

    def __init__(self, period_ms: float) -> None:
        self.rate = RateMeter()
        self.latest: Optional[ImuSample] = None
        self.n = 0
        self.first_ms: Optional[int] = None
        self.gaps = 0                           # samples the sensor skipped
        self.period_ms = period_ms

    def add(self, s: ImuSample) -> None:
        # A jump in the device clock bigger than 1.5 periods = missed sample(s)
        if self.latest is not None and s.device_time_ms - self.latest.device_time_ms > 1.5 * self.period_ms:
            self.gaps += 1
        if self.first_ms is None:
            self.first_ms = s.device_time_ms
        self.latest = s
        self.n += 1
        self.rate.tick(s.host_time)


def fmt_sensor(st: SensorStats) -> str:
    s = st.latest
    if s is None or s.euler is None or s.accel is None:
        return f"{'waiting...':^38}"
    ex, ey, ez = s.euler
    return (f"{ex:6.1f} {ey:6.1f} {ez:6.1f} | {s.accel[2]:5.2f} | {st.rate.hz:5.1f} Hz")


def main() -> None:
    ap = argparse.ArgumentParser(description="Read two IM948 sensors at once")
    ap.add_argument("--ports", nargs=2, required=True, metavar="PORT",
                    help="the two serial ports, e.g. /dev/cu.usbserial-1130 /dev/cu.usbserial-1140")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--hz", type=int, default=100, help="report rate per sensor (default 100)")
    ap.add_argument("--print-hz", type=float, default=5.0)
    args = ap.parse_args()

    names = ["A", "B"]
    readers: List[SensorReader] = [
        SensorReader(n, p, args.baud, args.hz) for n, p in zip(names, args.ports)]
    stats = [SensorStats(1000.0 / args.hz) for _ in readers]

    for name, port in zip(names, args.ports):
        print(f"Sensor {name} = {port}")
    for r in readers:
        r.start()

    one = "  angX   angY   angZ |  az   |   rate  "        # matches fmt_sensor()
    header = (f"{'':10}| {'Sensor A  [deg, m/s2]':<38} || Sensor B  [deg, m/s2]\n"
              f"{'time':>9} | {one}|| {one}")
    printed_header = False
    last_print = 0.0
    t0 = time.perf_counter()
    try:
        while True:
            # Drain both queues (non-blocking) - the main thread's only job
            for r, st in zip(readers, stats):
                while True:
                    try:
                        kind, item = r.out.get_nowait()
                    except queue.Empty:
                        break
                    if kind == "sample":
                        st.add(item)
                    else:
                        print(f"  [{r.name}] {item}")
            if all(r.error for r in readers):
                break
            now = time.perf_counter()
            if now - last_print >= 1.0 / args.print_hz and any(st.latest for st in stats):
                if not printed_header:
                    print("\n" + header)
                    printed_header = True
                last_print = now
                print(f"{now - t0:8.1f}s | " + " || ".join(fmt_sensor(st) for st in stats))
            time.sleep(0.005)
    except KeyboardInterrupt:
        pass

    for r in readers:
        r.stop_event.set()
    for r in readers:
        r.join(timeout=1.0)

    print("\n=== Summary ===")
    for r, st in zip(readers, stats):
        line = f"Sensor {r.name} ({r.port}): {st.n} samples"
        if st.n > 1 and st.latest is not None and st.first_ms is not None:
            span = (st.latest.device_time_ms - st.first_ms) / 1000
            if span > 0:
                line += f", {(st.n - 1) / span:.1f} Hz (device clock) over {span:.1f} s"
        line += f", gaps: {st.gaps}, checksum errors: {r.parser.stats['checksum_errors']}"
        if r.error:
            line += f", ERROR: {r.error}"
        print(line)


if __name__ == "__main__":
    main()
