#!/usr/bin/env python3
"""Capture AGV telemetry from USART3 and optionally send commands.

Usage:
  python agv_serial.py COM5                       # print everything, save logs/agv_<time>.csv
  python agv_serial.py COM5 -c "STATUS" -c "GET" -t 3

Every line is saved as received ('#' lines included). The firmware's current
CSV header names the columns. Commands are sent only when explicitly passed.
Requires: pip install pyserial
"""
import argparse
import datetime
import os
import sys
import time

try:
    import serial  # type: ignore
except ImportError:  # pragma: no cover
    sys.exit("pyserial missing: pip install pyserial")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("-c", "--cmd", action="append", default=[], help="command to send (repeatable)")
    ap.add_argument("-t", "--time", type=float, default=0.0, help="stop after N seconds (0 = Ctrl+C)")
    ap.add_argument("-o", "--out", default=None, help="output file (default logs/agv_<time>.csv)")
    ap.add_argument("-q", "--quiet", action="store_true", help="only print '#' lines")
    args = ap.parse_args()

    out = args.out or os.path.join("logs", datetime.datetime.now().strftime("agv_%Y%m%d_%H%M%S.csv"))
    os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
    with serial.Serial(args.port, args.baud, timeout=0.1) as ser, open(out, "w", encoding="ascii", errors="replace") as f:
        time.sleep(0.2)
        ser.reset_input_buffer()
        for c in args.cmd:
            ser.write((c.strip() + "\n").encode("ascii"))
            time.sleep(0.05)
        t0 = time.time()
        buf = b""
        try:
            while args.time <= 0 or time.time() - t0 < args.time:
                buf += ser.read(4096)
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    line = raw.decode("ascii", errors="replace").strip()
                    if not line:
                        continue
                    f.write(line + "\n")
                    if line.startswith("#") or not args.quiet:
                        print(line)
        except KeyboardInterrupt:
            pass
    print(f"saved {out}")


if __name__ == "__main__":
    main()
