#!/usr/bin/env python3
"""
imu_reader.py  -  IM948 protocol + background reader thread
============================================================

Part of the Rehab Monitor (Milestone 2). Two layers:

1. PROTOCOL (no serial code): build command packets, parse the byte stream
   into packets, decode 0x11 data reports. Unchanged from the Milestone 1
   connection test, which was verified on both sensors (100 Hz, 0 errors).

2. SensorReader: a background thread that owns ONE serial port. It sends the
   start-up commands, then reads, decodes and puts samples on a queue.
   The GUI only reads the queue, so a slow port can never freeze the
   window, and the GUI redrawing can never make us lose bytes.

Where the protocol comes from (nothing is guessed)
--------------------------------------------------
The IM948 vendor demo library "im948_CMD" V1.05 (C) and its Python port,
copied unchanged in many open-source IM948 projects:
  C:      im948_CMD.h / im948_CMD.c  (github.com/caneatonly/Acoustic_decoy_v2_code)
  Python: ori.py                     (github.com/jiesou/Screwdriver)
"[C: ...]" comments name the vendor function each part comes from.

Packet: 0x49 | address | length | body | checksum | 0x4D
        checksum = (address + length + body bytes) & 0xFF        [C: Cmd_PackAndTx]
Start-up: 0x12 set parameters, 0x03 wake, 0x19 start reporting  [vendor demo]
Report 0x11: tag(u16) + time ms(u32) + int16 blocks           [C: Cmd_RxUnpack]
"""

from __future__ import annotations

import queue
import struct
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import serial                      # pyserial
from serial.tools import list_ports


# =====================================================================
# PART 1 - Protocol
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


def is_valid_sample(s: ImuSample) -> bool:
    """The first report after start-up can be all zeros (quaternion 0,0,0,0)
    because the on-board fusion has not produced a value yet. A real
    quaternion always has length 1, so anything far from that is dropped."""
    if s.quat is None:
        return True
    norm2 = sum(q * q for q in s.quat)
    return 0.5 < norm2 < 1.5


CH340_VID = 0x1A86          # USB vendor ID of the CH340 adapters our IM948s use


def find_ports() -> List[str]:
    """Find the sensors' serial ports automatically, sorted by name.

    The number in /dev/cu.usbserial-XXXX depends on which USB socket is
    used, so we never hard-code it. Order of preference:
      1. CH340 adapters (USB vendor ID 1A86), i.e. our IM948 cables
      2. any other USB serial adapter (/dev/cu.usbserial-*, ttyUSB, ttyACM)
    Built-in ports (Bluetooth-Incoming-Port, debug-console) are ignored.
    On a Mac only the "cu." name is used (the "tty." twin would block).
    """
    ports = [p for p in list_ports.comports() if "/dev/tty." not in p.device]
    ch340 = sorted(p.device for p in ports if p.vid == CH340_VID)
    if ch340:
        return ch340
    return sorted(p.device for p in ports
                  if any(k in p.device for k in ("usbserial", "ttyUSB", "ttyACM", "COM")))


# =====================================================================
# PART 2 - Background reader thread
# =====================================================================

class SensorReader(threading.Thread):
    """
    Owns one serial port. Messages it puts on `self.queue`:
        ("info",   text)        e.g. "IM948 firmware V3.19"
        ("sample", ImuSample)   one decoded, valid data report
        ("error",  text)        the port failed; the thread has ended
    Call stop() to switch reporting off and close the port.
    """

    def __init__(self, name: str, port: str, baud: int = 115200,
                 report_hz: int = 100) -> None:
        super().__init__(name=f"reader-{name}", daemon=True)
        self.sensor_name = name
        self.port = port
        self.baud = baud
        self.report_hz = report_hz
        self.queue: "queue.Queue[tuple]" = queue.Queue()
        self.parser = Im948Parser()
        self.dropped_invalid = 0          # all-zero start-up readings skipped
        self._stop_event = threading.Event()

    def stop(self) -> None:
        self._stop_event.set()

    def _command(self, ser: serial.Serial, packet: bytes) -> None:
        """Send one command, wait like the vendor demo (0.2 s), report replies."""
        ser.write(packet)
        time.sleep(0.2)
        self.parser.feed(ser.read(ser.in_waiting))   # data during start-up is discarded
        for tag, body in self.parser.replies:
            if tag == 0x10:
                st = decode_status(body)
                self.queue.put(("info", f"{st.get('model', '?')} firmware {st.get('firmware', '?')}"))
        self.parser.replies.clear()

    def run(self) -> None:
        try:
            with serial.Serial(self.port, self.baud, timeout=0.05) as ser:
                ser.reset_input_buffer()
                self._command(ser, CMD_GET_STATUS)
                self._command(ser, cmd_set_params(self.report_hz))
                self._command(ser, CMD_WAKE)
                self._command(ser, CMD_REPORT_ON)
                self.queue.put(("info", "streaming"))
                while not self._stop_event.is_set():
                    for s in self.parser.feed(ser.read(ser.in_waiting or 1)):
                        if is_valid_sample(s):
                            self.queue.put(("sample", s))
                        else:
                            self.dropped_invalid += 1
                    self.parser.replies.clear()
                ser.write(CMD_REPORT_OFF)               # leave the sensor quiet
        except (serial.SerialException, OSError) as exc:
            self.queue.put(("error", str(exc)))
