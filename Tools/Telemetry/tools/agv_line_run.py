#!/usr/bin/env python3
"""Acknowledged AGV FULL/LINE capture; START is sent only when the user types it.

Raw logs contain timestamped HOST_TX and HOST_RX chunk records. RX records keep
both readable text and the original byte hex, including unfinished UART lines.
CSV retains all selected firmware fields and adds columns in physical units.
FULL is the CLI default. Estimated vehicle speed comes from encoder rpm and
the recorded wheel diameter/track width, not an external position measurement.
Only the CLI opens a serial port; run_session accepts fake serial/clock objects.
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import math
from pathlib import Path
import queue
import sys
import re
import threading
import time
from dataclasses import dataclass
from typing import Callable, TextIO


LINE_FIELDS = (
    "t_ms", "state", "raw1", "raw2", "raw3", "raw4", "raw5",
    "n1_e3", "n2_e3", "n3_e3", "n4_e3", "n5_e3", "e_raw_cmm",
    "e_meas_cmm", "e_pd_cmm", "d_raw_cmmps", "d_filt_cmmps", "found",
    "omega_mradps", "station", "fork", "end",
)
DERIVED_FIELDS = ("e_pd_mm", "e_raw_mm", "e_meas_mm", "t_s", "tracking_valid")
FULL_FIELDS = (
    "t_ms", "state", "err", "line_src", "raw1", "raw2", "raw3", "raw4", "raw5",
    "n1_e3", "n2_e3", "n3_e3", "n4_e3", "n5_e3", "e_raw_cmm", "e_meas_cmm",
    "e_pd_cmm", "d_raw_cmmps", "d_filt_cmmps", "vref_mmps", "omega_mradps",
    "sp_l_drpm", "sp_r_drpm", "meas_l_drpm", "meas_r_drpm", "err_l_drpm",
    "err_r_drpm", "pwm_l_dpct", "pwm_r_dpct", "cnt_l", "cnt_r", "s_mm",
    "color", "present", "found", "station", "fork", "end", "dt_us", "loop_us",
    "overruns", "tx_drop", "rx_overflow",
)
FULL_FIELDS_V8 = FULL_FIELDS + (
    "omega_pd_mradps", "guide_phase", "guide_method", "guide_valid", "line_width_cmm",
    "run_e_max_cmm", "run_e_ge3_ticks", "run_guide_unknown_ticks", "run_control_ticks",
)
FULL_FIELDS_V9 = FULL_FIELDS_V8 + ("vbat_mv", "batt")
FULL_DERIVED_FIELDS = DERIVED_FIELDS + (
    "state_name", "error_name", "color_name", "line_source_name",
    "d_raw_mmps", "d_filt_mmps", "omega_radps",
    "norm1", "norm2", "norm3", "norm4", "norm5", "vref_mps",
    "sp_l_rpm", "sp_r_rpm", "meas_l_rpm", "meas_r_rpm", "err_l_rpm", "err_r_rpm",
    "pwm_l_pct", "pwm_r_pct", "s_m", "dt_ms", "loop_ms",
    "v_l_meas_mps", "v_r_meas_mps", "v_meas_mps", "v_error_mps", "omega_meas_radps",
    "wheel_diameter_m", "track_width_m",
    "rpmL_ref", "rpmL_meas", "rpmR_ref", "rpmR_meas", "pwm_L_percent", "pwm_R_percent",
)
GUIDE_DERIVED_FIELDS = ("omega_pd_radps", "line_width_mm", "target_observed", "under_3mm_observed",
                        "run_e_max_mm", "run_pd_under3_recorded")
STATE_NAMES = ("INIT", "IDLE", "CALIB", "READY", "TO_LOAD", "WAIT_LOAD", "CLASSIFY",
               "TO_FORK", "BRANCH", "TO_END", "DONE", "STOP", "ERROR", "SERVICE")
ERROR_NAMES = ("NONE", "LINE_LOST", "RUN_TIMEOUT", "STALL", "OVERRUN", "SENSOR", "BATTERY")
COLOR_NAMES = ("NONE", "RED", "BLUE", "UNKNOWN")
LINE_SOURCE_NAMES = ("FULL", "LEFT", "RIGHT")
# Exact constants used by this firmware's src/app/app_config.h.
WHEEL_DIAMETER_M = 0.065
TRACK_WIDTH_M = 0.180
MOVING_STATES = {4, 7, 8, 9}
MOVING_NAMES = {"TO_LOAD", "TO_FORK", "BRANCH", "TO_END"}


def validate_rate(profile: str, hz: int):
    if profile not in ("FULL", "LINE"):
        raise ValueError("profile must be FULL or LINE")
    if type(hz) is not int or not 1 <= hz <= 100:
        raise ValueError("--hz must be an integer from 1 to 100")
    if profile == "FULL" and hz > 25:
        raise ValueError("FULL is limited to 25 Hz in this tool; use LINE for 100 Hz at 115200 baud")


class LineRunError(RuntimeError):
    pass


class StopRequested(LineRunError):
    pass


@dataclass
class RunResult:
    success: bool
    reason: str
    rows: int
    tracking_rows: int
    stop_confirmed: bool


class TelemetryCsvWriter:
    """Validate the selected firmware schema; other profiles never gate START."""

    def __init__(self, stream: TextIO, profile="FULL", *,
                 wheel_diameter_m=WHEEL_DIAMETER_M, track_width_m=TRACK_WIDTH_M):
        if profile not in ("FULL", "LINE"):
            raise ValueError("profile must be FULL or LINE")
        if any(not math.isfinite(value) or value <= 0 for value in (wheel_diameter_m, track_width_m)):
            raise ValueError("wheel diameter and track width must be finite and positive")
        self.profile = profile
        self.tag = "F" if profile == "FULL" else "L"
        self.fields = FULL_FIELDS if profile == "FULL" else LINE_FIELDS
        self.derived_fields = FULL_DERIVED_FIELDS if profile == "FULL" else DERIVED_FIELDS
        self.wheel_diameter_m, self.track_width_m = wheel_diameter_m, track_width_m
        self.stream = stream
        self.writer = csv.writer(stream, lineterminator="\n")
        self.header_seen = False
        self.rows = 0
        self.tracking_rows = 0

    def accept_header(self, line: str) -> bool:
        fields = tuple(line.split(","))
        candidates = (FULL_FIELDS, FULL_FIELDS_V8, FULL_FIELDS_V9) if self.profile == "FULL" else (LINE_FIELDS,)
        selected = next((candidate for candidate in candidates if fields == ("#H", self.tag) + candidate), None)
        if selected is None or (self.header_seen and selected != self.fields):
            return False
        if not self.header_seen:
            self.fields = selected
            if selected in (FULL_FIELDS_V8, FULL_FIELDS_V9):
                self.derived_fields = FULL_DERIVED_FIELDS + GUIDE_DERIVED_FIELDS
            self.output_fields = self.fields + self.derived_fields
            if selected == FULL_FIELDS_V9:
                # Preserve the user's original first 100 CSV columns exactly.
                self.output_fields = FULL_FIELDS_V8 + FULL_DERIVED_FIELDS + GUIDE_DERIVED_FIELDS + ("vbat_mv", "batt", "vbat_V", "battery_state_name")
            self.writer.writerow(self.output_fields)
            self.stream.flush()
        self.header_seen = True
        return True

    def consume(self, line: str, started: bool = False) -> dict[str, int] | None:
        if line.startswith(f"#H,{self.tag},"):
            self.accept_header(line)
            return None
        if not self.header_seen or not line.startswith(self.tag + ","):
            return None
        parts = line.split(",")[1:]
        if len(parts) != len(self.fields):
            return None
        try:
            if any(re.fullmatch(r"-?\d+", value) is None for value in parts):
                return None
            values = [int(value) for value in parts]
            row = dict(zip(self.fields, values))
            if row["t_ms"] < 0 or not 0 <= row["state"] <= 13 or row["found"] not in (0, 1):
                return None
            if any(not math.isfinite(float(value)) for value in values):
                return None
            if self.profile == "FULL" and (
                    not 0 <= row["err"] < len(ERROR_NAMES) or
                    not 0 <= row["color"] < len(COLOR_NAMES) or
                    not 0 <= row["line_src"] < len(LINE_SOURCE_NAMES) or
                    row["present"] not in (0, 1)):
                return None
            if self.profile == "FULL" and "guide_valid" in row and (
                    row["guide_valid"] not in (0, 1) or
                    not 0 <= row["guide_phase"] <= 4 or not 0 <= row["guide_method"] <= 5 or
                    row["line_width_cmm"] < 0):
                return None
            if "batt" in row and (row["batt"] not in (0, 1, 2, 3) or row["vbat_mv"] < 0):
                return None
            derived = {
                "e_pd_mm": f"{row['e_pd_cmm'] / 100:.2f}",
                "e_raw_mm": f"{row['e_raw_cmm'] / 100:.2f}",
                "e_meas_mm": f"{row['e_meas_cmm'] / 100:.2f}",
                "t_s": f"{row['t_ms'] / 1000:.3f}",
                "tracking_valid": int(started and row["state"] in MOVING_STATES and
                                      row["found"] == 1 and row.get("err", 0) == 0),
            }
            if self.profile == "FULL":
                derived.update(state_name=STATE_NAMES[row["state"]], error_name=ERROR_NAMES[row["err"]],
                               color_name=COLOR_NAMES[row["color"]],
                               line_source_name=LINE_SOURCE_NAMES[row["line_src"]])
                conversions = (
                    ("d_raw_cmmps", "d_raw_mmps", 100), ("d_filt_cmmps", "d_filt_mmps", 100),
                    ("omega_mradps", "omega_radps", 1000), ("vref_mmps", "vref_mps", 1000),
                    ("sp_l_drpm", "sp_l_rpm", 10), ("sp_r_drpm", "sp_r_rpm", 10),
                    ("meas_l_drpm", "meas_l_rpm", 10), ("meas_r_drpm", "meas_r_rpm", 10),
                    ("err_l_drpm", "err_l_rpm", 10), ("err_r_drpm", "err_r_rpm", 10),
                    ("pwm_l_dpct", "pwm_l_pct", 10), ("pwm_r_dpct", "pwm_r_pct", 10),
                    ("s_mm", "s_m", 1000), ("dt_us", "dt_ms", 1000), ("loop_us", "loop_ms", 1000),
                )
                for source, name, scale in conversions:
                    derived[name] = f"{row[source] / scale:.6f}"
                for sensor in range(1, 6):
                    derived[f"norm{sensor}"] = f"{row[f'n{sensor}_e3'] / 1000:.3f}"
                vl = row["meas_l_drpm"] / 10 * math.pi * self.wheel_diameter_m / 60
                vr = row["meas_r_drpm"] / 10 * math.pi * self.wheel_diameter_m / 60
                v = (vl + vr) / 2
                omega = (vr - vl) / self.track_width_m
                if not all(math.isfinite(value) for value in (vl, vr, v, omega)):
                    return None
                derived.update(v_l_meas_mps=f"{vl:.6f}", v_r_meas_mps=f"{vr:.6f}",
                               v_meas_mps=f"{v:.6f}", v_error_mps=f"{row['vref_mmps'] / 1000 - v:.6f}",
                               omega_meas_radps=f"{omega:.6f}",
                               wheel_diameter_m=f"{self.wheel_diameter_m:.6f}",
                               track_width_m=f"{self.track_width_m:.6f}")
                # Requested plotting column names, with the same physical units.
                derived.update(rpmL_ref=derived["sp_l_rpm"], rpmL_meas=derived["meas_l_rpm"],
                               rpmR_ref=derived["sp_r_rpm"], rpmR_meas=derived["meas_r_rpm"],
                               pwm_L_percent=derived["pwm_l_pct"], pwm_R_percent=derived["pwm_r_pct"])
                if "guide_valid" in row:
                    observed = int(row["guide_valid"] == 1)
                    derived.update(omega_pd_radps=f"{row['omega_pd_mradps']/1000:.6f}",
                                   line_width_mm=f"{row['line_width_cmm']/100:.2f}",
                                   target_observed=observed,
                                   under_3mm_observed=(int(abs(row["e_pd_cmm"]) < 300)
                                                      if observed and derived["tracking_valid"] else ""))
                    if min(row[key] for key in ("run_e_max_cmm", "run_e_ge3_ticks",
                                                "run_guide_unknown_ticks", "run_control_ticks")) < 0:
                        return None
                    derived.update(run_e_max_mm=f"{row['run_e_max_cmm']/100:.2f}",
                                   run_pd_under3_recorded=(int(row["err"] == 0 and row["run_e_ge3_ticks"] == 0 and
                                                               row["run_guide_unknown_ticks"] == 0)
                                                          if started and row["run_control_ticks"] > 0 else ""))
        except (ValueError, OverflowError):
            return None
        if "vbat_mv" in row:
            derived["vbat_V"] = row["vbat_mv"] / 1000
            derived["battery_state_name"] = ("NONE", "OK", "LOW", "EMPTY")[row["batt"]] if 0 <= row["batt"] < 4 else "UNKNOWN"
        combined = dict(row, **derived)
        self.writer.writerow([combined[name] for name in self.output_fields])
        self.stream.flush()
        self.rows += 1
        self.tracking_rows += derived["tracking_valid"]
        return row


class LineCsvWriter(TelemetryCsvWriter):
    """Compatibility API for the earlier LINE-only exporter."""
    def __init__(self, stream: TextIO):
        super().__init__(stream, "LINE")


class _Session:
    def __init__(self, ser, raw_fp, csv_fp, command_poll, monotonic, sleep, emit,
                 on_ready, startup_timeout, command_timeout, stream_timeout, cleanup_timeout,
                 profile="LINE", wheel_diameter_m=WHEEL_DIAMETER_M, track_width_m=TRACK_WIDTH_M,
                 telemetry_hz=20):
        validate_rate(profile, telemetry_hz)
        self.telemetry_hz = telemetry_hz
        self.ser, self.raw_fp = ser, raw_fp
        self.csv = TelemetryCsvWriter(csv_fp, profile, wheel_diameter_m=wheel_diameter_m,
                                      track_width_m=track_width_m)
        self.command_poll, self.clock, self.sleep = command_poll, monotonic, sleep
        self.emit, self.on_ready = emit, on_ready
        self.startup_timeout, self.command_timeout = startup_timeout, command_timeout
        self.stream_timeout, self.cleanup_timeout = stream_timeout, cleanup_timeout
        self.origin = self.clock()
        self.buffer = b""
        self.seq = 0
        self.received: list[tuple[int, str]] = []
        self.header_seq = 0
        self.latest: dict[str, int] | None = None
        self.latest_seq = 0
        self.latest_at = self.clock()
        self.link_confirmed = False
        self.intent_started = False
        self.started = False
        self.done = False
        self.interactive = False
        self.cleaning = False

    def _record(self, text: str):
        try:
            self.raw_fp.write(text)
            self.raw_fp.flush()
        except (OSError, ValueError):
            # A full/unavailable disk must not prevent cleanup STOP reaching UART.
            if not self.cleaning:
                raise

    def send(self, command: str):
        self._record(f"#HOST_TX,{self.clock() - self.origin:.6f},{command}\n")
        self.ser.write((command + "\r\n").encode("ascii"))
        if hasattr(self.ser, "flush"):
            self.ser.flush()
        self.emit(f"> {command}")

    def _line(self, line: str):
        self.seq += 1
        self.received.append((self.seq, line))
        if len(self.received) > 256:
            del self.received[:-128]
        if line.startswith("#"):
            self.emit(line)
        # A single OS read can contain the START ACK and following telemetry.
        # Mark the ACK here so subsequent frames in that same chunk are valid.
        if line == "#OK START" and self.intent_started and not self.cleaning:
            self.started = True
        if line.startswith(f"#H,{self.csv.tag},") and self.csv.accept_header(line):
            self.header_seq = self.seq
        try:
            row = self.csv.consume(line, self.started)
        except (OSError, ValueError):
            if not self.cleaning:
                raise
            row = None
        if row is not None:
            self.latest, self.latest_seq, self.latest_at = row, self.seq, self.clock()
        if self.cleaning:
            return
        if line.startswith("#AGV ") and self.link_confirmed:
            raise LineRunError("MCU rebooted after the link was verified; run aborted")
        if line.startswith("#ERR "):
            raise LineRunError(line)
        if line.startswith("#EVT,"):
            fields = line.split(",")
            if len(fields) >= 4 and fields[2] == "STATE":
                state = fields[3]
                if state == "ERROR":
                    raise LineRunError("MCU fault: " + ",".join(fields[3:]))
                if state in MOVING_NAMES and not self.intent_started:
                    raise LineRunError("Unexpected vehicle motion/autostart before user START")
                if state == "DONE" and self.started:
                    self.done = True
            elif len(fields) >= 3 and fields[2] == "START" and not self.intent_started:
                raise LineRunError("Unexpected autostart before user START")
        if row is not None and row["state"] in MOVING_STATES and not self.intent_started:
            raise LineRunError("Moving LINE frame before user START")
        if row is not None and row["state"] == 12:
            raise LineRunError(f"MCU ERROR state in {self.csv.profile} frame")
        if row is not None and row.get("err", 0) != 0:
            raise LineRunError("MCU fault code: " + str(row["err"]))
        if row is not None and row["state"] == 10 and self.started:
            self.done = True

    def pump(self):
        # Read bytes already queued instead of waiting for a 4096-byte batch.
        # Some USB-UART drivers can hold a large read until that batch fills.
        available = self.ser.in_waiting
        if not available:
            self.sleep(0.01)
            return
        chunk = self.ser.read(min(4096, available))
        if not chunk:
            self.sleep(0.01)
            return
        payload = {"text": chunk.decode("ascii", errors="backslashreplace"), "hex": chunk.hex()}
        self._record(f"#HOST_RX,{self.clock() - self.origin:.6f}," +
                     json.dumps(payload, ensure_ascii=True) + "\n")
        self.buffer += chunk
        if len(self.buffer) > 65536:
            raise LineRunError("UART line exceeded capture buffer; raw bytes were preserved")
        while b"\n" in self.buffer:
            raw, self.buffer = self.buffer.split(b"\n", 1)
            line = raw.decode("ascii", errors="replace").strip()
            if line:
                self._line(line)

    def _user_stop(self):
        if not self.interactive or self.cleaning:
            return
        command = self.command_poll()
        if command is not None:
            command = str(command).strip().upper()
            if command in ("STOP", "Q", "QUIT", "EXIT"):
                raise StopRequested("Stopped by user")
            if command:
                self.emit("Command ignored while waiting for MCU response; STOP is available")

    def await_line(self, predicate, after: int, timeout: float):
        deadline = self.clock() + timeout
        while True:
            for seq, line in self.received:
                if seq > after and predicate(line):
                    return seq, line
            # A read/flush/console update may cross the deadline. Never discard
            # an acknowledgement that was actually received and parsed.
            if self.clock() >= deadline:
                raise LineRunError("MCU response timeout")
            self._user_stop()
            self.pump()

    def command(self, command: str, predicate, timeout: float | None = None):
        after = self.seq
        self.send(command)
        return self.await_line(predicate, after, self.command_timeout if timeout is None else timeout)

    def startup_stop(self):
        self.emit("Waiting for MCU STOP confirmation; power MCU with motor power off/wheels raised.")
        deadline = self.clock() + self.startup_timeout
        next_send = self.clock()
        after = self.seq
        while True:
            for seq, line in self.received:
                if seq > after and line == "#OK STOP brake":
                    self.link_confirmed = True
                    return
            if self.clock() >= deadline:
                raise LineRunError("No #OK STOP brake from MCU. Check MCU power and USB-UART TX -> PB11.")
            if self.clock() >= next_send:
                self.send("STOP")
                next_send = self.clock() + 0.15
            self.pump()

    def setup(self):
        self.startup_stop()
        self.command("TELEM 0", lambda line: line == "#OK TELEM")
        self.command("RESET", lambda line: line.startswith("#OK RESET "))
        _, status = self.command("STATUS", lambda line: line.startswith("#STATUS state="))
        fields = dict(re.findall(r"([a-z_]+)=([^\s]+)", status))
        wanted = {"state": "READY", "error": "NONE", "cal_line": "1", "cal_color": "1", "tcs": "1"}
        if any(fields.get(key) != value for key, value in wanted.items()):
            raise LineRunError("MCU not READY with valid calibration/TCS: " + status)
        _, line = self.command("LINE", lambda line: line.startswith("#LINE "))
        if re.search(r"(?:^|\s)found=1(?:\s|$)", line) is None:
            raise LineRunError("Line not found; place the sensor over the start line")
        before = self.seq
        ack, _ = self.command(f"TELEM {self.telemetry_hz} {self.csv.profile}", lambda line: line == "#OK TELEM")
        deadline = self.clock() + self.command_timeout
        while True:
            if (self.header_seq > before and self.latest_seq > ack and
                    self.latest is not None and self.latest["state"] == 3 and self.latest["found"] == 1):
                return
            if self.clock() >= deadline:
                raise LineRunError(f"No fresh, valid READY {self.csv.profile} data after TELEM acknowledgement; START was not sent")
            self.pump()

    def _fresh_ready(self):
        return (self.latest is not None and self.latest["state"] == 3 and self.latest["found"] == 1 and
                self.clock() - self.latest_at <= self.stream_timeout)

    def capture(self):
        self.interactive = True
        self.emit(f"READY: CSV is receiving {self.csv.profile} data (requested {self.telemetry_hz} Hz). Place vehicle at start; type START then Enter. STOP cancels.")
        if self.on_ready:
            self.on_ready()
        while True:
            # Read first so a newly received lost-line/state sample cannot be
            # hidden by a previously valid READY sample when START is entered.
            self.pump()
            if self.clock() - self.latest_at > self.stream_timeout:
                raise LineRunError(f"{self.csv.profile} stream timed out; partial files were preserved")
            if self.done:
                if self.csv.tracking_rows == 0:
                    raise LineRunError(f"DONE received without valid moving {self.csv.profile} samples")
                return
            command = self.command_poll()
            if command is None:
                continue
            command = str(command).strip().upper()
            if command == "STOP":
                raise StopRequested("Stopped by user")
            if command == "START":
                if self.intent_started:
                    self.emit("START ignored: a run is already in progress")
                elif not self._fresh_ready():
                    self.emit(f"START refused: latest {self.csv.profile} sample must be fresh, READY and found=1")
                else:
                    self.intent_started = True
                    self.command("START", lambda line: line == "#OK START")
                    self.started = True
                    self.emit("RUNNING: recording CSV. Type STOP or Q then Enter to stop and save.")
            elif command:
                self.emit("Use START or STOP")

    def cleanup(self):
        self.cleaning = True
        after = self.seq
        deadline = self.clock() + self.cleanup_timeout
        next_send = self.clock()
        confirmed = False
        try:
            while True:
                if any(seq > after and line == "#OK STOP brake" for seq, line in self.received):
                    confirmed = True
                    break
                if self.clock() >= deadline:
                    break
                if self.clock() >= next_send:
                    self.send("STOP")
                    next_send = self.clock() + 0.2
                self.pump()
            if confirmed:
                self.emit("STOP confirmed by MCU")
                if "run_control_ticks" in self.csv.fields:
                    try:
                        _, final_stats = self.command("STATUS", lambda line: line.startswith("#PD_RUN "),
                                                      min(self.command_timeout, 0.8))
                        self.emit(final_stats)
                    except Exception:
                        self.emit("Final 100 Hz PD summary unavailable; retain raw log and query STATUS.")
                try:
                    self.command("TELEM 0", lambda line: line == "#OK TELEM", min(self.command_timeout, 0.5))
                except Exception:
                    self.emit("STOP confirmed; TELEM 0 acknowledgement unavailable")
            else:
                self.emit("WARNING: STOP not confirmed. Use the physical motor power switch.")
        except (Exception, KeyboardInterrupt) as error:
            self.emit("WARNING: cannot confirm STOP; use physical motor power switch: " + str(error))
        for stream in (self.raw_fp, self.csv.stream):
            try:
                stream.flush()
            except (OSError, ValueError):
                pass
        return confirmed


def run_session(ser, raw_fp: TextIO, csv_fp: TextIO, command_poll: Callable[[], str | None], *,
                monotonic=time.monotonic, sleep=time.sleep, emit=print, on_ready=None,
                startup_timeout=20.0, command_timeout=3.0, stream_timeout=3.0,
                cleanup_timeout=1.5, profile="LINE", wheel_diameter_m=WHEEL_DIAMETER_M,
                track_width_m=TRACK_WIDTH_M, telemetry_hz=20) -> RunResult:
    session = _Session(ser, raw_fp, csv_fp, command_poll, monotonic, sleep, emit, on_ready,
                       startup_timeout, command_timeout, stream_timeout, cleanup_timeout,
                       profile, wheel_diameter_m, track_width_m, telemetry_hz)
    success, reason = False, ""
    try:
        session.setup()
        session.capture()
        success, reason = True, f"DONE with valid moving {profile} data"
    except KeyboardInterrupt:
        reason = "Interrupted by user (Ctrl+C)"
    except Exception as error:
        reason = str(error)
    finally:
        confirmed = session.cleanup()
    if not confirmed:
        success = False
        reason += "; STOP was not confirmed"
    result = RunResult(success, reason, session.csv.rows, session.csv.tracking_rows, confirmed)
    emit(("COMPLETE: " if success else "INCOMPLETE: ") + reason)
    emit(f"CSV rows={result.rows}, valid moving rows={result.tracking_rows}")
    return result


def create_output_files(out_dir: Path, profile="LINE"):
    """Return (raw_path, csv_path, raw_stream, csv_stream), exclusive creation."""
    if profile not in ("FULL", "LINE"):
        raise ValueError("profile must be FULL or LINE")
    out_dir = Path(out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    for attempt in range(100):
        tag = dt.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        prefix = "agv_full" if profile == "FULL" else "bam_line"
        stem = f"{prefix}_{tag}" + (f"_{attempt}" if attempt else "")
        raw_path, csv_path = out_dir / (stem + ".raw.log"), out_dir / (stem + ".csv")
        try:
            raw_fp = raw_path.open("x", encoding="utf-8", newline="")
        except FileExistsError:
            continue
        try:
            csv_fp = csv_path.open("x", encoding="utf-8-sig", newline="")
        except FileExistsError:
            raw_fp.close()
            continue
        except Exception:
            raw_fp.close()
            raise
        return raw_path, csv_path, raw_fp, csv_fp
    raise LineRunError("Unable to create unique capture files")


def main(argv=None) -> int:
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8", errors="replace")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="USB-UART port, for example COM7")
    parser.add_argument("-b", "--baud", type=int, default=115200)
    parser.add_argument("--out-dir", type=Path, default=Path("logs"))
    parser.add_argument("--startup-timeout", type=float, default=20.0)
    parser.add_argument("--profile", choices=("FULL", "LINE"), default="FULL",
                        help="CSV data selection (default FULL)")
    parser.add_argument("--hz", type=int, default=20,
                        help="requested telemetry rate, 1..100 Hz; FULL at most 25 Hz (default 20)")
    parser.add_argument("--wheel-diameter-m", type=float, default=WHEEL_DIAMETER_M,
                        help="wheel diameter for encoder-derived speed, metres (default 0.065)")
    parser.add_argument("--track-width-m", type=float, default=TRACK_WIDTH_M,
                        help="track width for encoder-derived yaw rate, metres (default 0.180)")
    args = parser.parse_args(argv)
    try:
        validate_rate(args.profile, args.hz)
    except ValueError as error:
        parser.error(str(error))
    if not math.isfinite(args.startup_timeout) or args.startup_timeout <= 0:
        parser.error("--startup-timeout must be positive")
    if args.baud <= 0:
        parser.error("--baud must be positive")
    if any(not math.isfinite(value) or value <= 0 for value in (args.wheel_diameter_m, args.track_width_m)):
        parser.error("wheel diameter and track width must be finite and positive")
    try:
        import serial
    except ImportError:
        parser.error("pyserial missing; use PlatformIO's Python interpreter")
    raw_path, csv_path, raw_fp, csv_fp = create_output_files(args.out_dir, args.profile)
    print(f"RAW: {raw_path}", flush=True)
    print(f"CSV: {csv_path}", flush=True)
    commands: queue.Queue[str] = queue.Queue()

    def input_worker():
        while True:
            try:
                commands.put(input())
            except (EOFError, OSError):
                return

    def on_ready():
        threading.Thread(target=input_worker, daemon=True).start()

    def poll():
        try:
            return commands.get_nowait()
        except queue.Empty:
            return None

    def report(message):
        print(message, flush=True)

    try:
        with raw_fp, csv_fp:
            # Configure before opening; no DTR/RTS pulse is requested by this
            # program. Physical adapter/reset wiring remains user-specific.
            ser = serial.Serial(port=None, baudrate=args.baud, timeout=0.05, write_timeout=0.5)
            ser.port, ser.dtr, ser.rts = args.port, False, False
            with ser:
                result = run_session(ser, raw_fp, csv_fp, poll, emit=report, on_ready=on_ready,
                                     startup_timeout=args.startup_timeout, profile=args.profile,
                                     wheel_diameter_m=args.wheel_diameter_m, track_width_m=args.track_width_m,
                                     telemetry_hz=args.hz)
        return 0 if result.success else 1
    except (Exception, KeyboardInterrupt) as error:
        report("INCOMPLETE: " + str(error))
        report("Files were preserved; no complete run is claimed.")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
