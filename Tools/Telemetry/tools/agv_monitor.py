#!/usr/bin/env python3
"""Interactive Kiệt17 calibration console; does not start motion on opening.
Raw RX bytes and TX transcript are kept. FULL telemetry writes the plotting CSV.
Q + Enter or Ctrl+C sends STOP and closes the capture. Only pyserial required.
"""
import argparse
import datetime
from pathlib import Path
import queue
import sys
import threading
import time
from agv_line_run import TelemetryCsvWriter, STATE_NAMES


class Monitor:
    def __init__(self, ser, raw, csv, host, emit=print):
        self.ser, self.raw, self.host, self.emit = ser, raw, host, emit
        self.csv = TelemetryCsvWriter(csv, "FULL")
        self.buffer = b""
        self.stop_confirmed = False
        self.last_display = 0.0

    def send(self, command):
        self.host.write(datetime.datetime.now().isoformat() + " TX " + command + "\n")
        self.host.flush()
        self.ser.write((command + "\n").encode("ascii"))
        self.ser.flush()

    def pump(self):
        data = self.ser.read(max(1, min(getattr(self.ser, "in_waiting", 0), 8192)))
        self.raw.write(data)
        self.raw.flush()
        self.buffer += data
        if len(self.buffer) > 65536 and b"\n" not in self.buffer:
            raise RuntimeError("UART has no line endings; check baud")
        lines = []
        while b"\n" in self.buffer:
            raw, self.buffer = self.buffer.split(b"\n", 1)
            line = raw.decode("ascii", errors="replace").strip()
            lines.append(line)
            if line.startswith("#"):
                self.emit(line)
            if line.startswith("#H,F,") and not self.csv.accept_header(line):
                raise RuntimeError("FULL header differs from PD/PI firmware; check the uploaded image")
            row = self.csv.consume(line, started=True)
            if row and time.monotonic() - self.last_display >= 1:
                self.last_display = time.monotonic()
                self.emit(f"DATA {STATE_NAMES[row['state']]} e={row['e_pd_cmm']/100:.2f}mm "
                          f"rpmL={row['meas_l_drpm']/10:.1f} rpmR={row['meas_r_drpm']/10:.1f} "
                          f"cntL={row['cnt_l']} cntR={row['cnt_r']}")
        return lines

    def query(self, command, predicate, seconds=3):
        while getattr(self.ser, "in_waiting", 0):
            self.pump()
        self.send(command)
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            for line in self.pump():
                if predicate(line):
                    return line
                if line.startswith("#ERR"):
                    raise RuntimeError(line)
        raise RuntimeError("No confirmation: " + command)

    def stop(self):
        try:
            self.query("STOP", lambda x: x == "#OK STOP brake")
            line = self.query("STATUS", lambda x: x.startswith("#STATUS state="))
            self.stop_confirmed = "state=STOP " in line or "state=ERROR " in line
        except Exception as error:
            self.host.write("STOP_UNCONFIRMED " + str(error) + "\n")
            self.host.flush()
            self.stop_confirmed = False
        return self.stop_confirmed

    def run(self, commands):
        try:
            self.query("STOP", lambda x: x == "#OK STOP brake")
            self.query("TELEM 0", lambda x: x == "#OK TELEM")
            self.query("STATUS", lambda x: x.startswith("#STATUS state="))
            self.emit("UART commands + Enter. Exit and save: Q + Enter.")
            while True:
                self.pump()
                while not commands.empty():
                    text = commands.get().strip()
                    if text.upper() in {"Q", "QUIT", "EXIT"}:
                        return
                    if text:
                        self.send(text)
        except KeyboardInterrupt:
            pass
        finally:
            if not self.stop():
                self.emit("STOP NOT CONFIRMED. Use the physical motor power switch.")


def main():
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8", errors="replace")
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("port")
    ap.add_argument("--out-dir", default="logs/calib")
    args = ap.parse_args()
    import serial
    folder = Path(args.out_dir).resolve()
    folder.mkdir(parents=True, exist_ok=True)
    stem = folder / ("calib_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    print("RAW:", str(stem) + ".raw.log")
    print("CSV:", str(stem) + ".csv (FULL frames only; TELEM 20 FULL)")
    commands = queue.Queue()

    def keyboard():
        while True:
            try:
                commands.put(input())
            except (EOFError, OSError):
                return

    session = None
    try:
        with open(str(stem) + ".raw.log", "xb") as raw, \
             open(str(stem) + ".csv", "x", encoding="utf-8-sig", newline="") as csv, \
             open(str(stem) + ".host.log", "x", encoding="utf-8") as host:
            ser = serial.Serial(port=None, baudrate=115200, timeout=.05, write_timeout=.5)
            ser.port, ser.dtr, ser.rts = args.port, False, False
            with ser:
                session = Monitor(ser, raw, csv, host)
                threading.Thread(target=keyboard, daemon=True).start()
                session.run(commands)
        return 0 if session.stop_confirmed else 2
    except Exception as exc:
        print("ERROR:", exc, file=sys.stderr)
        return 1
    finally:
        print("Files saved:", stem)
        if session:
            print("FULL CSV rows:", session.csv.rows, "STOP confirmed:", session.stop_confirmed)


if __name__ == "__main__":
    sys.exit(main())
