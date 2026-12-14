#!/usr/bin/env python3
"""
imu_probe.py  -  find out why no bytes arrive from the IMU

The connection test received ZERO bytes (not even garbage), so this is not a
parsing problem. A wrong baud rate would still give random bytes. This script
tries, at each common baud rate:

  1. Just listening (does the sensor stream anything by itself?)
  2. Sending "LOG VERSION\r\n"  - read-only query from the HiPNUC manual
     (section 5, ASCII commands end with \r\n). A HiPNUC device answers with
     PNAME=..., APP_VER=... etc.
  3. Sending "LOG ENABLE\r\n"   - turns data output on for this port.
     This is NOT saved (no SAVECONFIG), so a power cycle undoes it.

It also tries both states of the DTR/RTS control lines, because on some
CH340 USB adapters these lines are wired to the module's reset/enable pin.

Usage:   python3 imu_probe.py --port /dev/cu.usbserial-130
"""

import argparse
import time

import serial

BAUDS = [115200, 921600, 460800, 230400, 256000, 57600, 38400, 19200, 9600]


def listen(ser, seconds):
    """Collect everything that arrives in `seconds`."""
    data = bytearray()
    t_end = time.time() + seconds
    while time.time() < t_end:
        data += ser.read(ser.in_waiting or 1)
    return bytes(data)


def show(label, data):
    if not data:
        print(f"    {label:22s}: 0 bytes")
        return
    has_sync = b"\x5a\xa5" in data
    text = data[:120].decode("ascii", errors="replace").replace("\r", "\\r").replace("\n", "\\n")
    print(f"    {label:22s}: {len(data)} bytes, HiPNUC 5a a5 header: {'YES' if has_sync else 'no'}")
    print(f"        hex : {data[:48].hex(' ')}")
    print(f"        text: {text}")


def probe(port, baud, dtr_rts):
    print(f"\n=== {baud} baud, DTR/RTS {'on' if dtr_rts else 'off'} ===")
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = port, baud, 0.05
    ser.dtr = ser.rts = dtr_rts          # set before opening
    ser.open()
    try:
        time.sleep(0.5)                  # give the module time if it was reset
        ser.reset_input_buffer()
        got = 0
        for label, cmd in [("listen", None),
                           ("after LOG VERSION", b"LOG VERSION\r\n"),
                           ("after LOG ENABLE", b"LOG ENABLE\r\n")]:
            if cmd:
                ser.write(cmd)
            data = listen(ser, 1.5)
            show(label, data)
            got += len(data)
        return got
    finally:
        ser.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    args = ap.parse_args()

    found = []
    for baud in BAUDS:
        for dtr_rts in (True, False):
            n = probe(args.port, baud, dtr_rts)
            if n:
                found.append((baud, dtr_rts, n))

    print("\n=== Summary ===")
    if not found:
        print("No bytes at any baud rate. Likely power/wiring (TX/RX swapped, no GND),")
        print("or the sensor is not a serial-streaming device on this port.")
    for baud, dtr_rts, n in found:
        print(f"{baud} baud, DTR/RTS {'on' if dtr_rts else 'off'}: {n} bytes")


if __name__ == "__main__":
    main()
