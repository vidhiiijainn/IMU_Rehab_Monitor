#!/usr/bin/env python3
"""
imu_connection_test.py  -  Milestone 1: IM948 connection test
==============================================================

What this script does
---------------------
1. Opens the IM948's USB serial port (CH340 adapter) with pyserial.
2. Sends the start-up commands the IM948 needs. It sends NOTHING until it is
   told to: set parameters (0x12), wake the sensor (0x03), and turn on
   active reporting (0x19).
3. Reads the byte stream, cuts it into packets, checks each checksum, and
   decodes the data reports (tag 0x11) into timestamp, acceleration,
   angular rate, Euler angles and quaternion.
4. Prints a reading a few times per second plus the measured sample rate.
   On Ctrl-C it turns reporting off again (0x18) and prints a summary.

Where the protocol comes from (nothing here is guessed)
-------------------------------------------------------
The IM948 uses its own vendor protocol, NOT the HiPNUC one. Every detail
below comes from the vendor's demo library "im948_CMD" (C, V1.05) and its
Python port, which many open-source IM948 projects copy unchanged:
  C:      im948_CMD.h / im948_CMD.c   (as found in
          github.com/caneatonly/Acoustic_decoy_v2_code, Peripherials/)
  Python: ori.py                      (github.com/jiesou/Screwdriver)
The references "[C: ...]" in the comments name the function each part
comes from.

Packet format [C: Cmd_PackAndTx, Cmd_GetPkt]:

    0x49 | address | length | body (length bytes) | checksum | 0x4D
    begin                                                    end

  * address: 255 (0xFF) = broadcast; we send to 255. The sensor answers
    with its own address, which is never 255.
  * checksum: (address + length + all body bytes) & 0xFF
  * body byte 0 is the command / reply tag.
  * Every packet WE send starts with a 50-byte preamble
    (47 x 0x00, 0xFF, 0x00, 0xFF) that wakes the module's UART if it is
    asleep.

Data report body, tag 0x11 [C: Cmd_RxUnpack, case 0x11]:

    byte 0     0x11
    byte 1-2   subscribe tag (uint16, little endian): which blocks follow
    byte 3-6   timestamp since power-on (uint32, little endian) [ms]
    byte 7...  the subscribed blocks, in bit order, each value int16 LE:
      bit 0x0002  accel incl. gravity XYZ  x 0.00478515625  -> m/s^2 (+-16 g)
      bit 0x0004  angular rate XYZ         x 0.06103515625  -> deg/s (+-2000)
      bit 0x0020  quaternion W X Y Z       x 1/32768        -> unitless
      bit 0x0040  Euler angle X Y Z        x 0.0054931640625 -> deg (+-180)
    (Other bits, e.g. 0x0001 accel without gravity, 0x0008 magnetometer,
     0x0010 temperature/pressure, are skipped by this test via the tag.)

Usage
-----
    python3 imu_connection_test.py --list
    python3 imu_connection_test.py --port /dev/cu.usbserial-1130
    python3 imu_connection_test.py --port /dev/cu.usbserial-1130 --raw

Only dependency: pyserial  (pip3 install pyserial).  Works on Python 3.8+.
"""

from __future__ import annotations

import argparse
import struct
import sys
import time
from collections import deque
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import serial                      # pyserial
from serial.tools import list_ports


# =====================================================================
# PART 1 - Protocol (no serial-port code here, so imu_reader.py can
#          reuse it unchanged in Milestone 2)
# =====================================================================

PKT_BEGIN = 0x49                   # [C: CmdPacket_Begin]
PKT_END = 0x4D                     # [C: CmdPacket_End]
BROADCAST_ADDR = 0xFF              # [C: targetDeviceAddress = 255]
MAX_BODY_RX = 73                   # [C: CmdPacketMaxDatSizeRx]
MAX_BODY_TX = 31                   # [C: CmdPacketMaxDatSizeTx]
# 50-byte wake-up preamble sent before every command [C: Cmd_PackAndTx]
PREAMBLE = bytes(47) + b"\xff\x00\xff"

# Scale factors int16 -> physical units [C: im948_CMD.h]
SCALE_ACCEL = 0.00478515625        # 9.8*16/32768   -> m/s^2
SCALE_GYRO = 0.06103515625         # 2000/32768     -> deg/s
SCALE_ANGLE = 0.0054931640625      # 180/32768      -> deg
SCALE_QUAT = 0.000030517578125     # 1/32768

# Subscribe-tag bits [C: Cmd_RxUnpack case 0x11]. Each block's size in
# bytes, in the order the blocks appear in the packet.
TAG_BLOCKS = [
    (0x0001, "accel_no_g", 6),     # accel without gravity
    (0x0002, "accel", 6),          # accel with gravity
    (0x0004, "gyro", 6),
    (0x0008, "mag", 6),
    (0x0010, "temp_baro", 8),      # temp int16 + pressure int24 + height int24
    (0x0020, "quat", 8),
    (0x0040, "euler", 6),
    (0x0080, "position", 6),
    (0x0100, "steps", 5),          # uint32 steps + uint8 activity flags
    (0x0200, "accel_sensor", 6),
    (0x0400, "adc", 2),
    (0x0800, "gpio", 1),
]

# What we subscribe to: accel (with gravity) + gyro + quaternion + Euler
REPORT_TAG = 0x0002 | 0x0004 | 0x0020 | 0x0040      # = 0x0066

# Names of reply tags, for printing the sensor's answers [C: Cmd_RxUnpack]
REPLY_NAMES = {
    0x02: "sensor asleep", 0x03: "sensor awake", 0x10: "status",
    0x12: "parameters set", 0x18: "reporting off", 0x19: "reporting on",
}


def build_packet(body: bytes, address: int = BROADCAST_ADDR) -> bytes:
    """Wrap a command body in preamble + frame + checksum [C: Cmd_PackAndTx]."""
    if not 0 < len(body) <= MAX_BODY_TX:
        raise ValueError("command body must be 1-31 bytes")
    checksum = (address + len(body) + sum(body)) & 0xFF
    return PREAMBLE + bytes([PKT_BEGIN, address, len(body)]) + body + bytes([checksum, PKT_END])


# ---- Commands used by this test [C: Cmd_12, Cmd_03, Cmd_19, Cmd_18, Cmd_10] ----

def cmd_set_params(report_hz: int, report_tag: int = REPORT_TAG,
                   compass_on: bool = False) -> bytes:
    """0x12: set parameters. Values other than report_hz/tag/compass are the
    ones the vendor's Python demo uses."""
    body = bytes([
        0x12,
        5,                    # accStill: still-detection accel threshold
        255,                  # stillToZero: INS speed -> 0 at once when still
        0,                    # moveToZero: off
        ((2 & 3) << 1) | (1 if compass_on else 0),  # barometer filter 2, compass on/off
        report_hz,            # active report rate 0-250 Hz (0 = 0.5 Hz)
        1,                    # gyro filter 0-2
        3,                    # accel filter 0-4
        5,                    # compass filter 0-9
        report_tag & 0xFF, (report_tag >> 8) & 0xFF,
    ])
    return build_packet(body)


CMD_WAKE = build_packet(b"\x03")           # wake sensor
CMD_REPORT_ON = build_packet(b"\x19")      # start active reporting
CMD_REPORT_OFF = build_packet(b"\x18")     # stop active reporting
CMD_GET_STATUS = build_packet(b"\x10")     # read properties and status


@dataclass
class ImuSample:
    """One decoded 0x11 data report."""
    host_time: float                 # time.perf_counter() at decode [s]
    device_time_ms: int              # sensor clock since power-on [ms]
    accel: Optional[Tuple[float, float, float]] = None   # m/s^2, incl. gravity
    gyro: Optional[Tuple[float, float, float]] = None    # deg/s
    quat: Optional[Tuple[float, float, float, float]] = None  # w, x, y, z
    euler: Optional[Tuple[float, float, float]] = None   # angle X, Y, Z [deg]


def _vec(body: bytes, pos: int, n: int, scale: float) -> tuple:
    return tuple(v * scale for v in struct.unpack_from("<%dh" % n, body, pos))


def decode_report(body: bytes, host_time: float) -> ImuSample:
    """Decode a 0x11 report body [C: Cmd_RxUnpack case 0x11]."""
    tag, t_ms = struct.unpack_from("<HI", body, 1)
    s = ImuSample(host_time, t_ms)
    pos = 7
    for bit, name, size in TAG_BLOCKS:
        if not tag & bit:
            continue
        if name == "accel":
            s.accel = _vec(body, pos, 3, SCALE_ACCEL)
        elif name == "gyro":
            s.gyro = _vec(body, pos, 3, SCALE_GYRO)
        elif name == "quat":
            s.quat = _vec(body, pos, 4, SCALE_QUAT)
        elif name == "euler":
            s.euler = _vec(body, pos, 3, SCALE_ANGLE)
        pos += size
    return s


def decode_status(body: bytes) -> Dict[str, object]:
    """Decode the 0x10 status reply [C: Cmd_RxUnpack case 0x10]."""
    def text(a, b):
        return body[a:b].split(b"\x00")[0].decode("ascii", "replace")
    info = {
        "sensor_on": bool(body[4] >> 3 & 1),
        "auto_report_on": bool(body[4] >> 4 & 1),
        "compass_on": bool(body[4] & 1),
        "report_hz": body[5],
        "subscribe_tag": "0x%04X" % (body[9] | body[10] << 8),
    }
    if len(body) >= 27:
        info["firmware"] = text(21, 27)
    if len(body) > 27:
        info["model"] = text(27, len(body))
    return info


class Im948Parser:
    """
    Byte stream -> packets, following the vendor's state machine
    [C: Cmd_GetPkt]: wait for 0x49, read address (reject 255) and length
    (1-73), read the body, check the checksum, check the 0x4D end byte.
    Any mismatch drops back to hunting for the next 0x49.
    """

    def __init__(self) -> None:
        self.buf = bytearray()
        self.stats = {"reports": 0, "replies": 0, "checksum_errors": 0,
                      "bad_frames": 0, "bytes_in": 0}
        self.replies: List[Tuple[int, bytes]] = []     # (tag, body) of non-0x11 packets

    def feed(self, data: bytes) -> List[ImuSample]:
        now = time.perf_counter()
        self.stats["bytes_in"] += len(data)
        self.buf.extend(data)
        samples: List[ImuSample] = []
        while True:
            start = self.buf.find(PKT_BEGIN)
            if start < 0:
                self.buf.clear()
                break
            del self.buf[:start]
            if len(self.buf) < 3:
                break                                   # need address + length
            addr, length = self.buf[1], self.buf[2]
            if addr == BROADCAST_ADDR or not 1 <= length <= MAX_BODY_RX:
                del self.buf[0]                         # not a real packet start
                continue
            total = 3 + length + 2                      # begin,addr,len + body + cs,end
            if len(self.buf) < total:
                break                                   # wait for the rest
            body = bytes(self.buf[3:3 + length])
            checksum, end = self.buf[3 + length], self.buf[4 + length]
            if (addr + length + sum(body)) & 0xFF != checksum:
                self.stats["checksum_errors"] += 1
                del self.buf[0]
                continue
            if end != PKT_END:
                self.stats["bad_frames"] += 1
                del self.buf[0]
                continue
            del self.buf[:total]
            if body[0] == 0x11 and length >= 7:
                samples.append(decode_report(body, now))
                self.stats["reports"] += 1
            else:
                self.stats["replies"] += 1
                self.replies.append((body[0], body))
        return samples


class RateMeter:
    """Sample rate over a sliding window (last `window` seconds)."""

    def __init__(self, window: float = 2.0) -> None:
        self.window = window
        self.times: deque = deque()

    def tick(self, t: float) -> None:
        self.times.append(t)
        while self.times and t - self.times[0] > self.window:
            self.times.popleft()

    @property
    def hz(self) -> float:
        if len(self.times) < 2:
            return 0.0
        return (len(self.times) - 1) / (self.times[-1] - self.times[0])


# =====================================================================
# PART 2 - Command-line test program
# =====================================================================

def list_serial_ports() -> None:
    ports = sorted(list_ports.comports(), key=lambda p: p.device)
    if not ports:
        print("No serial ports found. Is the adapter plugged in?")
    for p in ports:
        print(f"{p.device:40s} {p.description}  [{p.hwid}]")


def print_replies(parser: Im948Parser) -> None:
    """Show the sensor's answers to our commands."""
    for tag, body in parser.replies:
        name = REPLY_NAMES.get(tag, "reply")
        if tag == 0x10:
            print(f"  <- 0x10 status: {decode_status(body)}")
        else:
            print(f"  <- 0x{tag:02X} {name}")
    parser.replies.clear()


def start_sensor(ser: serial.Serial, parser: Im948Parser, report_hz: int) -> None:
    """Start-up sequence from the vendor demo: 0x12 params, 0x03 wake,
    0x19 reporting on. Plus 0x10 status first, to show who we talk to."""
    steps = [
        ("0x10 read status", CMD_GET_STATUS),
        (f"0x12 set parameters ({report_hz} Hz, tag 0x{REPORT_TAG:04X}, 6-axis)",
         cmd_set_params(report_hz)),
        ("0x03 wake sensor", CMD_WAKE),
        ("0x19 start reporting", CMD_REPORT_ON),
    ]
    for label, packet in steps:
        print(f"-> {label}")
        ser.write(packet)
        time.sleep(0.2)                               # demo waits 0.2 s between commands
        parser.feed(ser.read(ser.in_waiting))
        print_replies(parser)


def fmt(v: Optional[tuple], width: int = 7, prec: int = 2) -> str:
    if v is None:
        return " ".join(["   --  "] * 3)
    return " ".join(f"{x:{width}.{prec}f}" for x in v)


def run(port: str, baud: int, report_hz: int, print_hz: float, raw: bool) -> None:
    parser = Im948Parser()
    rate = RateMeter()
    first_ms = last_ms = None
    n = 0
    last_print = 0.0

    with serial.Serial(port, baud, timeout=0.1) as ser:
        ser.reset_input_buffer()
        print(f"Opened {port} at {baud} baud.\n")
        start_sensor(ser, parser, report_hz)

        if raw:                                       # debugging aid: show bytes
            print("\nRaw bytes for 3 s (packets start with 49, end with 4d):")
            t_end = time.time() + 3
            while time.time() < t_end:
                chunk = ser.read(64)
                if chunk:
                    print(chunk.hex(" "))
            ser.write(CMD_REPORT_OFF)
            return

        print("\nStreaming. Ctrl-C to stop.\n")
        print(" t_dev[s] |  ax     ay     az [m/s2] |  gx     gy     gz [dps] |"
              " angX   angY   angZ [deg] |  qw     qx     qy     qz  |  rate")
        t_start = time.perf_counter()
        try:
            while True:
                for s in parser.feed(ser.read(ser.in_waiting or 1)):
                    n += 1
                    rate.tick(s.host_time)
                    if first_ms is None:
                        first_ms = s.device_time_ms
                    last_ms = s.device_time_ms
                    if s.host_time - last_print >= 1.0 / print_hz:
                        last_print = s.host_time
                        q = s.quat or (0, 0, 0, 0)
                        print(f"{s.device_time_ms / 1000:9.3f} | {fmt(s.accel, 6)} | "
                              f"{fmt(s.gyro, 6)} | {fmt(s.euler, 6)} | "
                              f"{q[0]:6.3f} {q[1]:6.3f} {q[2]:6.3f} {q[3]:6.3f} | "
                              f"{rate.hz:5.1f} Hz")
                print_replies(parser)
                if n == 0 and time.perf_counter() - t_start > 3.0:
                    print("\nNo data reports after 3 s. Parser stats:", parser.stats)
                    print("Please send me this output, and the output with --raw.")
                    t_start = float("inf")            # warn once
        except KeyboardInterrupt:
            pass
        finally:
            ser.write(CMD_REPORT_OFF)                 # leave the sensor quiet

    print("\n=== Summary ===")
    print(f"Data reports decoded : {n}")
    print(f"Parser stats         : {parser.stats}")
    if n > 1 and last_ms is not None and last_ms > first_ms:
        span = (last_ms - first_ms) / 1000
        print(f"Rate (device clock)  : {(n - 1) / span:.1f} Hz over {span:.1f} s")
    print(f"Rate (host, last 2 s): {rate.hz:.1f} Hz")


def main() -> None:
    ap = argparse.ArgumentParser(description="IM948 connection test")
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    ap.add_argument("--port", help="serial port, e.g. /dev/cu.usbserial-1130")
    ap.add_argument("--baud", type=int, default=115200,
                    help="baud rate (vendor demo default 115200)")
    ap.add_argument("--hz", type=int, default=100,
                    help="report rate to request from the sensor, 1-250 (default 100)")
    ap.add_argument("--print-hz", type=float, default=5.0,
                    help="lines printed per second (default 5)")
    ap.add_argument("--raw", action="store_true",
                    help="send the start commands, then hex-dump 3 s of raw bytes")
    args = ap.parse_args()

    if args.list or not args.port:
        list_serial_ports()
        if not args.port:
            print("\nRun again with --port <device from the list above>.")
        return
    try:
        run(args.port, args.baud, max(1, min(args.hz, 250)), args.print_hz, args.raw)
    except serial.SerialException as exc:
        print(f"Serial error: {exc}", file=sys.stderr)
        print("Check the port name and close other programs using it.", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
