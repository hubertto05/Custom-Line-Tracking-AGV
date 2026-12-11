"""Host-only regression tests. Never imports/opens a real serial port."""
from __future__ import annotations

import csv
import heapq
import importlib.util
import io
import pathlib
import sys
import tempfile
import unittest
from unittest import mock

MODULE_PATH = pathlib.Path(__file__).resolve().parents[1] / "tools" / "agv_line_run.py"
spec = importlib.util.spec_from_file_location("agv_line_run_under_test", MODULE_PATH)
logger = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = logger
spec.loader.exec_module(logger)

LINE_COLUMNS = [
    "t_ms", "state", "raw1", "raw2", "raw3", "raw4", "raw5",
    "n1_e3", "n2_e3", "n3_e3", "n4_e3", "n5_e3",
    "e_raw_cmm", "e_meas_cmm", "e_pd_cmm", "d_raw_cmmps", "d_filt_cmmps",
    "found", "omega_mradps", "station", "fork", "end",
]
HEADER = "#H,L," + ",".join(LINE_COLUMNS)
STATUS_READY = (
    "#STATUS state=READY error=NONE cal_line=1 cal_color=1 tcs=1 "
    "params_v=6 source=flash\n"
    "#STATUS v_task_mps=0.300 v_ref_mps=0.000 red_branch=LEFT "
    "blue_branch=RIGHT end_on_white=1 autostart_pending=0"
)
LINE_FOUND = "#LINE raw=3500 3500 600 3500 3500 norm=0 0 1 0 0 e_raw_mm=0.000 e_pd_mm=0.000 found=1"


def frame(t_ms=100, state=3, found=1, error=-235):
    values = dict.fromkeys(LINE_COLUMNS, 0)
    values.update(t_ms=t_ms, state=state, found=found, e_pd_cmm=error,
                  e_meas_cmm=error, e_raw_cmm=-300, n3_e3=1000,
                  raw1=3500, raw2=3500, raw3=600, raw4=3500, raw5=3500)
    return "L," + ",".join(str(values[name]) for name in LINE_COLUMNS)


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += max(0.0, seconds)


class FlushingStringIO(io.StringIO):
    def __init__(self):
        super().__init__()
        self.flushes = 0

    def flush(self):
        self.flushes += 1
        return super().flush()


class FakeSerial:
    """Deterministic pyserial-like bytes, with virtual time and partial reads."""
    def __init__(self, clock, on_write=None):
        self.clock = clock
        self.on_write = on_write
        self.timeout = 0.05
        self.write_timeout = 0.2
        self.is_open = True
        self.events = []
        self.sequence = 0
        self.buffer = bytearray()
        self.writes = []
        self.max_chunk = 4096
        self.interrupt_at = None
        self.interrupted = False
        self.disconnect_at = None
        self.broken = False

    def queue(self, text, delay=0.01):
        if isinstance(text, str):
            text = (text.rstrip("\r\n") + "\n").encode("ascii")
        self.sequence += 1
        heapq.heappush(self.events, (self.clock.now + delay, self.sequence, text))

    def _pump(self):
        while self.events and self.events[0][0] <= self.clock.now + 1e-9:
            _, _, content = heapq.heappop(self.events)
            self.buffer.extend(content)

    def _check_signal(self):
        if self.interrupt_at is not None and not self.interrupted and self.clock.now >= self.interrupt_at:
            self.interrupted = True
            raise KeyboardInterrupt
        if self.disconnect_at is not None and self.clock.now >= self.disconnect_at:
            self.broken = True
        if self.broken:
            self.clock.sleep(self.timeout)
            raise OSError("mock serial disconnected")

    @property
    def in_waiting(self):
        self._pump()
        return len(self.buffer)

    def read(self, size=1):
        self._check_signal()
        self._pump()
        if not self.buffer:
            deadline = self.clock.now + self.timeout
            if self.events and self.events[0][0] <= deadline:
                self.clock.now = max(self.clock.now, self.events[0][0])
            else:
                self.clock.now = deadline
            self._check_signal()
            self._pump()
        count = min(size, self.max_chunk, len(self.buffer))
        result = bytes(self.buffer[:count])
        del self.buffer[:count]
        return result

    def write(self, content):
        for line in content.decode("ascii").splitlines():
            command = line.strip()
            if not command:
                continue
            self.writes.append((self.clock.now, command))
            if self.broken:
                self.clock.sleep(self.timeout)
                raise OSError("mock serial disconnected")
            if self.on_write:
                self.on_write(command, self)
        return len(content)

    def flush(self):
        pass

    def close(self):
        self.is_open = False

    def commands(self):
        return [command for _, command in self.writes]


class Scenario:
    """A real-firmware-shaped protocol peer; individual gates can be removed."""
    def __init__(self, **options):
        self.options = options
        self.clock = FakeClock()
        self.serial = FakeSerial(self.clock, self.respond)
        self.start_time = None
        self.stop_count = 0
        self.boot_at = options.get("boot_at", 3.0)
        if options.get("late_boot"):
            self.serial.queue("#AGV PD omega / direct encoder PI, v_ref=0.300 m/s. HELP", delay=self.boot_at)
            self.serial.queue("#AUTOSTART armed for power-on in 1s; STOP cancels", delay=self.boot_at + 0.01)

    def respond(self, command, serial):
        if self.options.get("no_ack"):
            return
        if self.options.get("late_boot") and self.clock.now < self.boot_at:
            return
        if command == "STOP":
            self.stop_count += 1
            if self.options.get("moving_before_start") and self.stop_count == 1:
                serial.queue("#EVT,1010,STATE,TO_LOAD", delay=0.005)
            serial.queue("#OK STOP brake")
        elif command == "RESET":
            serial.queue("#OK RESET to wait; START required")
        elif command == "STATUS":
            serial.queue(self.options.get("status", STATUS_READY))
        elif command == "LINE":
            serial.queue(self.options.get("line", LINE_FOUND))
        elif command.startswith("TELEM"):
            is_line = "LINE" in command and command.split()[1] != "0"
            if is_line:
                if self.options.get("reboot_setup"):
                    serial.queue("#AGV PD omega / direct encoder PI, v_ref=0.300 m/s. HELP", delay=0.003)
                if not self.options.get("no_header"):
                    serial.queue(self.options.get("header", HEADER), delay=0.005)
                if not self.options.get("no_telem_ack"):
                    serial.queue("#OK TELEM", delay=0.01)
                if self.options.get("invalid_frames"):
                    serial.queue("F,100,3,0", delay=0.02)
                    serial.queue("L,100,3", delay=0.03)
                    serial.queue(frame(error="nan"), delay=0.04)
                    serial.queue(frame(state="broken"), delay=0.045)
                if not self.options.get("no_fresh"):
                    serial.queue(frame(t_ms=int((self.clock.now + 0.06) * 1000)), delay=0.06)
            else:
                serial.queue("#OK TELEM")
        elif command == "START":
            self.start_time = self.clock.now
            base_t = int(self.clock.now * 1000)
            if self.options.get("same_chunk_start"):
                serial.queue("#OK START\n" + frame(t_ms=base_t + 10, state=4) + "\n" +
                             frame(t_ms=base_t + 20, state=9) + "\n" +
                             frame(t_ms=base_t + 30, state=10, found=0) +
                             "\n#EVT,400,STATE,DONE", delay=0.01)
                return
            if not self.options.get("no_start_ack"):
                serial.queue("#OK START", delay=0.01)
            serial.queue(frame(t_ms=base_t + 40, state=4, error=-235), delay=0.04)
            serial.queue(frame(t_ms=base_t + 90, state=4, error=125), delay=0.09)
            if self.options.get("interrupt"):
                serial.interrupt_at = self.clock.now + 0.12
            if self.options.get("disconnect"):
                serial.disconnect_at = self.clock.now + 0.12
            if self.options.get("reboot_run"):
                serial.queue("#AGV PD omega / direct encoder PI, v_ref=0.300 m/s. HELP", delay=0.12)
                return
            if self.options.get("error_run"):
                serial.queue("#EVT,300,STATE,ERROR,SENSOR", delay=0.12)
                return
            if self.options.get("stream_gap"):
                return
            if self.options.get("long_healthy_wait"):
                for i in range(20):
                    serial.queue(frame(t_ms=base_t + 130 + i * 50, state=5), delay=0.13 + i * 0.05)
                serial.queue(frame(t_ms=base_t + 1130, state=9), delay=1.13)
                serial.queue(frame(t_ms=base_t + 1180, state=10, found=0), delay=1.18)
                serial.queue("#EVT,400,STATE,DONE", delay=1.19)
                return
            serial.queue(frame(t_ms=base_t + 130, state=5, error=-999), delay=0.13)
            serial.queue(frame(t_ms=base_t + 170, state=9, error=-50), delay=0.17)
            serial.queue(frame(t_ms=base_t + 220, state=10, found=0, error=0), delay=0.22)
            serial.queue("#EVT,400,STATE,DONE", delay=0.23)


class LineRunProtocolTests(unittest.TestCase):
    def run_case(self, scenario, *, poll_override=None, startup_timeout=1.5):
        self.raw = FlushingStringIO()
        self.csv = FlushingStringIO()
        self.messages = []
        self.ready_times = []
        self.poll_count = 0

        def on_ready(*args, **kwargs):
            self.ready_times.append(scenario.clock.now)
            if scenario.options.get("line_lost_when_ready"):
                scenario.serial.queue(frame(t_ms=int(scenario.clock.now * 1000) + 1,
                                            state=3, found=0), delay=0.0)

        def command_poll():
            self.poll_count += 1
            if poll_override:
                return poll_override(self.poll_count)
            return "START" if self.poll_count == 1 else None

        self.result = logger.run_session(
            scenario.serial, self.raw, self.csv, command_poll,
            monotonic=scenario.clock.monotonic, sleep=scenario.clock.sleep,
            emit=self.messages.append, on_ready=on_ready,
            startup_timeout=startup_timeout, command_timeout=0.3,
            stream_timeout=0.4, cleanup_timeout=0.4,
        )
        return self.result

    def assert_no_start(self, scenario):
        self.assertNotIn("START", scenario.serial.commands())
        self.assertFalse(self.result.success)
        self.assertTrue(self.result.reason)

    def test_actual_boot_only_log_without_command_ack_never_starts(self):
        scenario = Scenario(no_ack=True)
        scenario.serial.queue("#AGV PD omega / direct encoder PI, v_ref=0.300 m/s. HELP")
        scenario.serial.queue("#H,F,t_ms,state,err", delay=0.02)
        scenario.serial.queue("#AUTOSTART armed for power-on in 1s; STOP cancels", delay=0.03)
        scenario.serial.queue("#EVT,1010,STATE,TO_LOAD", delay=0.1)
        self.run_case(scenario)
        self.assert_no_start(scenario)
        self.assertEqual(0, self.result.tracking_rows)
        self.assertFalse(self.result.stop_confirmed)
        self.assertIn("#AGV", self.raw.getvalue())
        self.assertIn("#AUTOSTART", self.raw.getvalue())
        self.assertLess(scenario.clock.now, 4.0)

    def test_delayed_power_on_retries_stop_before_starting(self):
        scenario = Scenario(late_boot=True)
        self.run_case(scenario, startup_timeout=5.0)
        self.assertTrue(self.result.success, self.result.reason)
        self.assertGreaterEqual(scenario.stop_count, 2)
        self.assertGreaterEqual(scenario.start_time, 3.0)
        self.assertEqual(1, scenario.serial.commands().count("START"))

    def test_unrequested_motion_before_start_aborts_instead_of_resetting_and_rerunning(self):
        scenario = Scenario(moving_before_start=True)
        self.run_case(scenario)
        self.assert_no_start(scenario)
        self.assertIn("STOP", scenario.serial.commands())

    def test_wrong_ack_does_not_satisfy_telem_gate(self):
        scenario = Scenario(no_telem_ack=True)
        self.run_case(scenario)
        self.assert_no_start(scenario)
        self.assertEqual(0, self.poll_count)

    def test_missing_line_header_refuses_start(self):
        scenario = Scenario(no_header=True)
        self.run_case(scenario)
        self.assert_no_start(scenario)

    def test_ack_and_header_without_fresh_line_sample_refuse_start(self):
        scenario = Scenario(no_fresh=True)
        self.run_case(scenario)
        self.assert_no_start(scenario)
        self.assertEqual([], self.ready_times)

    def test_invalid_header_and_invalid_frames_do_not_open_start_gate(self):
        scenario = Scenario(header="#H,L,t_ms,state,e_pd_cmm,found", no_fresh=True, invalid_frames=True)
        self.run_case(scenario)
        self.assert_no_start(scenario)
        self.assertEqual(0, self.result.tracking_rows)

    def test_bad_frames_with_valid_header_still_need_a_valid_fresh_frame(self):
        scenario = Scenario(no_fresh=True, invalid_frames=True)
        self.run_case(scenario)
        self.assert_no_start(scenario)

    def test_failed_line_preflight_never_polls_for_start(self):
        scenario = Scenario(line=LINE_FOUND.replace("found=1", "found=0"))
        self.run_case(scenario)
        self.assert_no_start(scenario)
        self.assertEqual(0, self.poll_count)

    def test_failed_status_preflight_refuses_start(self):
        scenario = Scenario(status=STATUS_READY.replace("cal_color=1", "cal_color=0"))
        self.run_case(scenario)
        self.assert_no_start(scenario)

    def test_reboot_during_setup_invalidates_prior_acks(self):
        scenario = Scenario(reboot_setup=True)
        self.run_case(scenario)
        self.assert_no_start(scenario)

    def test_reboot_during_capture_stops_and_never_restarts(self):
        scenario = Scenario(reboot_run=True)
        self.run_case(scenario)
        self.assertFalse(self.result.success)
        self.assertEqual(1, scenario.serial.commands().count("START"))
        self.assertTrue(self.result.stop_confirmed)

    def test_start_ack_lost_sends_stop_without_start_retry(self):
        scenario = Scenario(no_start_ack=True)
        self.run_case(scenario)
        self.assertFalse(self.result.success)
        self.assertEqual(1, scenario.serial.commands().count("START"))
        self.assertGreaterEqual(scenario.stop_count, 2)

    def test_success_csv_scaling_and_done_cleanup_with_partial_serial_reads(self):
        scenario = Scenario(invalid_frames=True)
        scenario.serial.max_chunk = 7
        self.run_case(scenario)
        self.assertTrue(self.result.success, self.result.reason)
        self.assertTrue(self.result.stop_confirmed)
        self.assertEqual(1, scenario.serial.commands().count("START"))
        self.assertEqual(1, len(self.ready_times))
        rows = list(csv.DictReader(io.StringIO(self.csv.getvalue())))
        self.assertGreaterEqual(len(rows), 3)
        self.assertTrue(all(None not in row and None not in row.values() for row in rows))
        self.assertTrue(any(abs(float(row["e_pd_mm"]) + 2.35) < 1e-8 for row in rows))
        self.assertTrue(all("nan" not in row.values() for row in rows))
        self.assertGreaterEqual(self.result.tracking_rows, 2)
        self.assertGreater(self.raw.flushes, 0)
        self.assertGreater(self.csv.flushes, 0)
        commands = scenario.serial.commands()
        self.assertEqual("STOP", commands[-2])
        self.assertTrue(commands[-1].startswith("TELEM 0"))

    def test_keyboard_interrupt_attempts_stop_and_flushes_logs(self):
        scenario = Scenario(interrupt=True)
        self.run_case(scenario)
        self.assertTrue(scenario.serial.interrupted)
        self.assertTrue(self.result.stop_confirmed)
        self.assertGreaterEqual(scenario.stop_count, 2)
        self.assertGreater(self.raw.flushes, 0)
        self.assertGreater(self.csv.flushes, 0)

    def test_fault_event_stops_capture(self):
        scenario = Scenario(error_run=True)
        self.run_case(scenario)
        self.assertFalse(self.result.success)
        self.assertTrue(self.result.stop_confirmed)

    def test_line_stream_gap_stops_instead_of_waiting_forever(self):
        scenario = Scenario(stream_gap=True)
        self.run_case(scenario)
        self.assertFalse(self.result.success)
        self.assertTrue(self.result.stop_confirmed)
        self.assertLess(scenario.clock.now, 4.0)

    def test_serial_disconnect_retains_received_rows_and_never_claims_confirmed_stop(self):
        scenario = Scenario(disconnect=True)
        self.run_case(scenario)
        self.assertFalse(self.result.success)
        self.assertFalse(self.result.stop_confirmed)
        self.assertGreater(self.result.tracking_rows, 0)
        self.assertGreater(self.raw.flushes, 0)
        self.assertGreater(self.csv.flushes, 0)

    def test_latest_lost_line_refuses_typed_start_even_after_setup_was_ready(self):
        scenario = Scenario(line_lost_when_ready=True)
        self.run_case(scenario)
        self.assertEqual(1, len(self.ready_times))
        self.assertGreater(self.poll_count, 0)
        self.assert_no_start(scenario)
        self.assertTrue(self.result.stop_confirmed)

    def test_start_ack_moving_frames_and_done_in_one_chunk_are_counted_correctly(self):
        scenario = Scenario(same_chunk_start=True)
        self.run_case(scenario)
        self.assertTrue(self.result.success, self.result.reason)
        self.assertEqual(1, scenario.serial.commands().count("START"))
        self.assertEqual(2, self.result.tracking_rows)
        self.assertTrue(self.result.stop_confirmed)

    def test_healthy_waiting_for_cargo_keeps_recording_past_stream_timeout(self):
        scenario = Scenario(long_healthy_wait=True)
        self.run_case(scenario)
        self.assertTrue(self.result.success, self.result.reason)
        self.assertGreater(scenario.clock.now - scenario.start_time, 1.0)
        rows = list(csv.DictReader(io.StringIO(self.csv.getvalue())))
        waiting = [row for row in rows if row["state"] == "5"]
        self.assertEqual(20, len(waiting))
        self.assertTrue(all(row["tracking_valid"] == "0" for row in waiting))


class LineCsvAndOutputTests(unittest.TestCase):
    def test_csv_rejects_data_before_header_and_counts_only_valid_moving_rows(self):
        stream = FlushingStringIO()
        writer = logger.LineCsvWriter(stream)
        self.assertIsNone(writer.consume(frame(state=4), started=True))
        self.assertEqual(0, writer.rows)
        self.assertTrue(writer.accept_header(HEADER))
        for state, found, started, expected in [
            (3, 1, False, 0), (4, 1, True, 1), (7, 1, True, 1),
            (8, 1, True, 1), (9, 1, True, 1), (5, 1, True, 0),
            (6, 1, True, 0), (10, 0, True, 0), (9, 0, True, 0),
            (4, 1, False, 0),
        ]:
            self.assertIsNotNone(writer.consume(frame(state=state, found=found), started=started))
            rows = list(csv.DictReader(io.StringIO(stream.getvalue())))
            self.assertEqual(expected, int(rows[-1]["tracking_valid"]))
        self.assertEqual(10, writer.rows)
        self.assertEqual(4, writer.tracking_rows)
        self.assertEqual(-2.35, float(rows[1]["e_pd_mm"]))
        self.assertEqual(-3.00, float(rows[1]["e_raw_mm"]))
        self.assertEqual(-2.35, float(rows[1]["e_meas_mm"]))

    def test_repeated_header_does_not_create_duplicate_csv_header_rows(self):
        stream = io.StringIO()
        writer = logger.LineCsvWriter(stream)
        writer.accept_header(HEADER)
        writer.consume(frame(state=3))
        writer.accept_header(HEADER)
        writer.consume(frame(state=4), started=True)
        rows = list(csv.reader(io.StringIO(stream.getvalue())))
        self.assertEqual(3, len(rows))
        self.assertEqual("t_ms", rows[0][0])
        self.assertNotEqual("t_ms", rows[1][0])

    def test_exclusive_file_creation_never_overwrites_existing_capture_pair(self):
        fixed_time = logger.dt.datetime(2026, 11, 28, 21, 0, 0, 123456)

        class FrozenDatetime:
            @classmethod
            def now(cls):
                return fixed_time

        with tempfile.TemporaryDirectory(prefix="tmp_line_run_", dir=pathlib.Path(__file__).parent) as tmp:
            folder = pathlib.Path(tmp)
            old_raw = folder / "bam_line_20261128_210000_123456.raw.log"
            old_csv = folder / "bam_line_20261128_210000_123456.csv"
            old_raw.write_text("KEEP ORIGINAL RAW", encoding="utf8")
            old_csv.write_text("KEEP ORIGINAL CSV", encoding="utf8")
            with mock.patch.object(logger.dt, "datetime", FrozenDatetime):
                raw_path, csv_path, raw_fp, csv_fp = logger.create_output_files(folder)
                with raw_fp, csv_fp:
                    raw_fp.write("NEW RAW")
                    csv_fp.write("NEW CSV")
            self.assertNotEqual(old_raw, raw_path)
            self.assertNotEqual(old_csv, csv_path)
            self.assertEqual("KEEP ORIGINAL RAW", old_raw.read_text(encoding="utf8"))
            self.assertEqual("KEEP ORIGINAL CSV", old_csv.read_text(encoding="utf8"))
            self.assertEqual("NEW RAW", raw_path.read_text(encoding="utf8"))
            self.assertEqual("NEW CSV", csv_path.read_text(encoding="utf-8-sig"))

    def test_csv_only_filename_collision_is_also_not_overwritten(self):
        fixed_time = logger.dt.datetime(2026, 11, 28, 21, 0, 0, 123456)

        class FrozenDatetime:
            @classmethod
            def now(cls):
                return fixed_time

        with tempfile.TemporaryDirectory(prefix="tmp_line_run_", dir=pathlib.Path(__file__).parent) as tmp:
            folder = pathlib.Path(tmp)
            old_csv = folder / "bam_line_20261128_210000_123456.csv"
            old_csv.write_text("KEEP CSV", encoding="utf8")
            with mock.patch.object(logger.dt, "datetime", FrozenDatetime):
                raw_path, csv_path, raw_fp, csv_fp = logger.create_output_files(folder)
                raw_fp.close()
                csv_fp.close()
            self.assertNotEqual(old_csv, csv_path)
            self.assertEqual("KEEP CSV", old_csv.read_text(encoding="utf8"))
            self.assertTrue(raw_path.exists())
            self.assertTrue(csv_path.exists())


class LateReplySerial:
    """Models the real log: one read returns STOP ACK after 3.25 seconds."""
    def __init__(self, clock, read_delay=3.25):
        self.clock = clock
        self.read_delay = read_delay
        self.pending = b""
        self.read_sizes = []

    @property
    def in_waiting(self):
        return len(self.pending)

    def write(self, data):
        if data.strip() == b"STOP":
            self.pending += b"#OK STOP brake\r\n#EVT,860070,STATE,STOP\r\n"
        elif data.strip() == b"TELEM 0":
            self.pending += b"#OK TELEM\r\n"
        return len(data)

    def read(self, size=1):
        self.read_sizes.append(size)
        self.clock.sleep(self.read_delay)
        result, self.pending = self.pending[:size], self.pending[size:]
        return result

    def flush(self):
        pass


class SlowReadAcknowledgementTests(unittest.TestCase):
    def make_session(self, serial, clock):
        self.messages = []
        return logger._Session(
            serial, io.StringIO(), io.StringIO(), lambda: None,
            clock.monotonic, clock.sleep, self.messages.append, None,
            1.5, 1.5, 3.0, 1.5,
        )

    def test_cleanup_accepts_stop_ack_already_received_after_slow_read(self):
        clock = FakeClock()
        serial = LateReplySerial(clock)
        session = self.make_session(serial, clock)
        self.assertTrue(session.cleanup())
        self.assertIn("STOP confirmed by MCU", self.messages)
        self.assertFalse(any("WARNING:" in message for message in self.messages))

    def test_command_accepts_ack_parsed_by_final_read(self):
        clock = FakeClock()
        serial = LateReplySerial(clock)
        session = self.make_session(serial, clock)
        _, response = session.command("TELEM 0", lambda line: line == "#OK TELEM")
        self.assertEqual("#OK TELEM", response)

    def test_startup_accepts_stop_ack_parsed_by_final_read(self):
        clock = FakeClock()
        serial = LateReplySerial(clock)
        session = self.make_session(serial, clock)
        session.startup_stop()
        self.assertTrue(session.link_confirmed)

    def test_pump_requests_only_bytes_currently_available(self):
        clock = FakeClock()
        serial = LateReplySerial(clock, read_delay=0)
        serial.pending = b"#OK TELEM\r\n"
        available = len(serial.pending)
        session = self.make_session(serial, clock)
        session.pump()
        self.assertEqual([available], serial.read_sizes)

    def test_pump_does_not_issue_large_blocking_read_when_idle(self):
        clock = FakeClock()
        serial = LateReplySerial(clock, read_delay=0)
        session = self.make_session(serial, clock)
        session.pump()
        self.assertEqual([], serial.read_sizes)
        self.assertGreater(clock.now, 0)


if __name__ == "__main__":
    unittest.main()
