#!/usr/bin/env python3
"""
WT61C (WitMotion, BMI160) UART unit test

Usage:
  pip install pyserial
  python3 wt61c_test.py                       # /dev/ttyUSB0, 115200
  python3 wt61c_test.py --port /dev/ttyUSB1 --baud 9600
  python3 wt61c_test.py --reset-yaw           # sets the Z angle to 0 at start (FF AA 52)

Protocol (WitMotion WT61 doc):
  11-byte packet: 0x55, TYPE, 8 data bytes (4 x int16, little endian), SUM
  TYPE 0x51 accel  : raw/32768*16   [g],    4th value = temperature
  TYPE 0x52 gyro   : raw/32768*2000 [deg/s]
  TYPE 0x53 angle  : raw/32768*180  [deg]
  SUM = low 8 bits of (0x55 + TYPE + data bytes)
"""
import argparse
import math
import struct
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial is missing: pip install pyserial")

PKT_LEN = 11
TYPES = {0x51: "acc", 0x52: "gyro", 0x53: "angle"}


def parse(buf, state, stats):
    """Pull every complete packet out of buf; returns the bytes left over."""
    i = 0
    while len(buf) - i >= PKT_LEN:
        if buf[i] != 0x55 or buf[i + 1] not in TYPES:
            i += 1
            stats["resync"] += 1
            continue
        pkt = buf[i:i + PKT_LEN]
        if (sum(pkt[:10]) & 0xFF) != pkt[10]:
            stats["bad_sum"] += 1
            i += 1
            continue
        v = struct.unpack("<hhhh", bytes(pkt[2:10]))
        kind = TYPES[pkt[1]]
        if kind == "acc":
            state["acc"] = [x / 32768 * 16 for x in v[:3]]
            state["temp"] = v[3] / 32768 * 96.38 + 36.53
        elif kind == "gyro":
            state["gyro"] = [x / 32768 * 2000 for x in v[:3]]
            stats["gyro_sum"] = [s + g for s, g in zip(stats["gyro_sum"], state["gyro"])]
            stats["gyro_n"] += 1
        else:
            state["angle"] = [x / 32768 * 180 for x in v[:3]]
        stats["count"][kind] += 1
        i += PKT_LEN
    return buf[i:]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--reset-yaw", action="store_true", help="send FF AA 52 (Z angle -> 0)")
    args = ap.parse_args()

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.05)
    except serial.SerialException as e:
        sys.exit(f"Cannot open {args.port}: {e}\n"
                 "-> check the port with ls /dev/ttyUSB*, and the dialout group")

    if args.reset_yaw:
        ser.write(bytes([0xFF, 0xAA, 0x52]))
        print("Sent: Z angle reset (FF AA 52)")

    state = {"acc": [0, 0, 0], "gyro": [0, 0, 0], "angle": [0, 0, 0], "temp": 0.0}
    stats = {"count": {k: 0 for k in TYPES.values()}, "bad_sum": 0, "resync": 0,
             "gyro_sum": [0.0, 0.0, 0.0], "gyro_n": 0}
    buf = bytearray()
    t0 = t_print = time.time()
    raw_bytes = 0
    print(f"Reading {args.port} @ {args.baud} ... (Ctrl+C to stop)\n")

    try:
        while True:
            chunk = ser.read(256)
            raw_bytes += len(chunk)
            buf += chunk
            buf = parse(buf, state, stats)

            now = time.time()
            if now - t_print >= 0.2:
                t_print = now
                el = max(now - t0, 1e-6)
                a, g, ang = state["acc"], state["gyro"], state["angle"]
                anorm = math.sqrt(sum(x * x for x in a))
                rate = stats["count"]["acc"] / el
                sys.stdout.write(
                    "\r"
                    f"acc[g] {a[0]:+6.3f} {a[1]:+6.3f} {a[2]:+6.3f} |a|={anorm:5.3f}  "
                    f"gyro[dps] {g[0]:+8.2f} {g[1]:+8.2f} {g[2]:+8.2f}  "
                    f"angle[deg] R{ang[0]:+7.2f} P{ang[1]:+7.2f} Y{ang[2]:+7.2f}  "
                    f"T{state['temp']:5.1f}C  {rate:5.1f}Hz  badsum {stats['bad_sum']}   "
                )
                sys.stdout.flush()
                if el > 3 and raw_bytes == 0:
                    print("\n\nNo bytes for 3 s: check wiring (TX<->RX crossed), power, and the baud rate (115200 / 9600).")
                    break
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()

    el = time.time() - t0
    n = stats["gyro_n"]
    print("\n\n===== Summary =====")
    print(f"Time {el:.1f} s, bytes {raw_bytes}")
    for k, c in stats["count"].items():
        print(f"  {k:5s} packets {c:6d}  ({c / max(el, 1e-6):.1f} Hz)")
    print(f"  checksum errors {stats['bad_sum']}, resync skips {stats['resync']}")
    if n:
        bias = [s / n for s in stats["gyro_sum"]]
        print(f"  mean gyro (bias if it sat still) [dps]: {bias[0]:+.3f} {bias[1]:+.3f} {bias[2]:+.3f}")


if __name__ == "__main__":
    main()
