"""FULL-profile regressions, using simulated serial only."""
import csv
import io
import math
import sys
import types
import unittest
from unittest import mock

from test_agv_line_run import logger, Scenario, FakeClock, HEADER as LINE_HEADER, frame as line_frame

# Copied independently from the delivered firmware's hdr_full in telemetry.c.
FULL_HEADER = "#H,F,t_ms,state,err,line_src,raw1,raw2,raw3,raw4,raw5,n1_e3,n2_e3,n3_e3,n4_e3,n5_e3,e_raw_cmm,e_meas_cmm,e_pd_cmm,d_raw_cmmps,d_filt_cmmps,vref_mmps,omega_mradps,sp_l_drpm,sp_r_drpm,meas_l_drpm,meas_r_drpm,err_l_drpm,err_r_drpm,pwm_l_dpct,pwm_r_dpct,cnt_l,cnt_r,s_mm,color,present,found,station,fork,end,dt_us,loop_us,overruns,tx_drop,rx_overflow"


def full_frame(t_ms=100, state=3, found=1, **updates):
    row = dict.fromkeys(FULL_HEADER.split(",")[2:], 0)
    row.update(t_ms=t_ms, state=state, found=found, raw1=3500, raw2=3400, raw3=600,
               raw4=3300, raw5=3450, n1_e3=125, n2_e3=250, n3_e3=1000,
               n4_e3=750, n5_e3=875, e_raw_cmm=-300, e_meas_cmm=-235, e_pd_cmm=-235,
               d_raw_cmmps=-12345, d_filt_cmmps=6789, vref_mmps=300, omega_mradps=1250,
               sp_l_drpm=800, sp_r_drpm=1000, meas_l_drpm=750, meas_r_drpm=900,
               err_l_drpm=50, err_r_drpm=100, pwm_l_dpct=-123, pwm_r_dpct=456,
               cnt_l=-1334, cnt_r=1319, s_mm=6541, color=2, present=1, station=1,
               fork=1, dt_us=10000, loop_us=230, overruns=2, tx_drop=3, rx_overflow=4)
    row.update(updates)
    return "F," + ",".join(str(row[name]) for name in FULL_HEADER.split(",")[2:])


class FullScenario(Scenario):
    def respond(self, command, serial):
        if command == "TELEM 20 FULL":
            serial.queue(LINE_HEADER if self.options.get("wrong_profile") else FULL_HEADER, delay=0.005)
            serial.queue("#OK TELEM", delay=0.01)
            serial.queue(line_frame() if self.options.get("wrong_profile") else full_frame(), delay=0.06)
        elif command == "START":
            self.start_time = self.clock.now
            serial.queue("#OK START", delay=0.01)
            serial.queue(full_frame(state=4), delay=0.04)
            if self.options.get("full_fault"):
                serial.queue(full_frame(t_ms=150, state=12, err=5), delay=0.09)
            else:
                serial.queue(full_frame(t_ms=150, state=9), delay=0.09)
                serial.queue(full_frame(t_ms=200, state=10, found=0), delay=0.15)
                serial.queue("#EVT,200,STATE,DONE", delay=0.16)
        else:
            super().respond(command, serial)


class FullCsvTests(unittest.TestCase):
    def export(self, **updates):
        stream = io.StringIO()
        writer = logger.TelemetryCsvWriter(stream, "FULL")
        self.assertTrue(writer.accept_header(FULL_HEADER))
        self.assertIsNotNone(writer.consume(full_frame(state=4, **updates), started=True))
        return writer, next(csv.DictReader(io.StringIO(stream.getvalue())))

    def test_full_schema_matches_all_43_delivered_firmware_columns(self):
        self.assertEqual(43, len(logger.FULL_FIELDS))
        self.assertEqual(tuple(FULL_HEADER.split(",")[2:]), logger.FULL_FIELDS)

    def test_every_native_field_is_preserved_without_metadata_rows(self):
        stream = io.StringIO()
        writer = logger.TelemetryCsvWriter(stream, "FULL")
        writer.consume(FULL_HEADER)
        writer.consume("#OK TELEM")
        original = full_frame(state=4)
        writer.consume(original, started=True)
        writer.consume(FULL_HEADER)
        records = list(csv.reader(io.StringIO(stream.getvalue())))
        self.assertEqual(2, len(records))
        self.assertEqual(original.split(",")[1:], records[1][:43])
        self.assertEqual(len(records[0]), len(records[1]))
        self.assertEqual(len(records[0]), len(set(records[0])))

    def test_speed_pwm_distance_and_time_units_are_not_confused(self):
        _, row = self.export()
        expected = {"e_pd_mm": -2.35, "sp_l_rpm": 80, "sp_r_rpm": 100,
                    "meas_l_rpm": 75, "meas_r_rpm": 90, "err_l_rpm": 5, "err_r_rpm": 10,
                    "pwm_l_pct": -12.3, "pwm_r_pct": 45.6, "s_m": 6.541,
                    "dt_ms": 10, "loop_ms": 0.230, "vref_mps": 0.300,
                    "omega_radps": 1.250, "d_raw_mmps": -123.45, "d_filt_mmps": 67.89,
                    "rpmL_ref": 80, "rpmL_meas": 75, "rpmR_ref": 100, "rpmR_meas": 90,
                    "pwm_L_percent": -12.3, "pwm_R_percent": 45.6}
        for key, value in expected.items():
            with self.subTest(column=key):
                self.assertAlmostEqual(value, float(row[key]), places=6)
        self.assertEqual("-1334", row["cnt_l"])
        self.assertEqual("1319", row["cnt_r"])
        self.assertEqual("3", row["tx_drop"])
        self.assertEqual("4", row["rx_overflow"])

    def test_vehicle_speed_is_derived_from_both_encoder_speeds(self):
        _, row = self.export()
        vl, vr = 75 * math.pi * 0.065 / 60, 90 * math.pi * 0.065 / 60
        self.assertAlmostEqual(vl, float(row["v_l_meas_mps"]), places=6)
        self.assertAlmostEqual(vr, float(row["v_r_meas_mps"]), places=6)
        self.assertAlmostEqual((vl + vr) / 2, float(row["v_meas_mps"]), places=6)
        self.assertAlmostEqual((vr - vl) / 0.180, float(row["omega_meas_radps"]), places=6)
        self.assertAlmostEqual(0.3 - (vl + vr) / 2, float(row["v_error_mps"]), places=6)

    def test_reverse_rotation_and_custom_geometry_are_recorded(self):
        stream = io.StringIO()
        writer = logger.TelemetryCsvWriter(stream, "FULL", wheel_diameter_m=0.1, track_width_m=0.2)
        writer.accept_header(FULL_HEADER)
        writer.consume(full_frame(state=4, meas_l_drpm=-600, meas_r_drpm=600), started=True)
        row = next(csv.DictReader(io.StringIO(stream.getvalue())))
        self.assertEqual(0, float(row["v_meas_mps"]))
        self.assertAlmostEqual(math.pi, float(row["omega_meas_radps"]), places=6)
        self.assertEqual(0.1, float(row["wheel_diameter_m"]))
        self.assertEqual(0.2, float(row["track_width_m"]))

    def test_named_states_colors_and_normalized_sensor_values(self):
        _, row = self.export(line_src=2)
        self.assertEqual("TO_LOAD", row["state_name"])
        self.assertEqual("NONE", row["error_name"])
        self.assertEqual("BLUE", row["color_name"])
        self.assertEqual("RIGHT", row["line_source_name"])
        self.assertEqual([0.125, 0.250, 1.0, 0.750, 0.875], [float(row[f"norm{i}"]) for i in range(1, 6)])

    def test_fault_frame_never_counts_as_valid_tracking(self):
        writer, row = self.export(err=5)
        self.assertEqual("SENSOR", row["error_name"])
        self.assertEqual("0", row["tracking_valid"])
        self.assertEqual(0, writer.tracking_rows)

    def test_line_profile_cannot_satisfy_full_header_or_data(self):
        stream = io.StringIO()
        writer = logger.TelemetryCsvWriter(stream, "FULL")
        self.assertFalse(writer.accept_header(LINE_HEADER))
        self.assertIsNone(writer.consume(line_frame(), started=True))
        self.assertEqual("", stream.getvalue())

    def test_missing_or_reordered_full_columns_are_rejected(self):
        writer = logger.TelemetryCsvWriter(io.StringIO(), "FULL")
        self.assertFalse(writer.accept_header(FULL_HEADER.replace(",rx_overflow", "")))
        self.assertFalse(writer.accept_header(FULL_HEADER.replace("cnt_l,cnt_r", "cnt_r,cnt_l")))

    def test_invalid_full_numeric_fields_are_rejected(self):
        writer = logger.TelemetryCsvWriter(io.StringIO(), "FULL")
        writer.accept_header(FULL_HEADER)
        for updates in ({"meas_l_drpm": "nan"}, {"pwm_l_dpct": "12.5"}, {"err": 99}, {"color": 99}):
            with self.subTest(updates=updates):
                self.assertIsNone(writer.consume(full_frame(**updates), started=True))
        self.assertEqual(0, writer.rows)

    def test_invalid_geometry_is_rejected(self):
        for value in (0, -1, float("nan"), float("inf")):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    logger.TelemetryCsvWriter(io.StringIO(), "FULL", wheel_diameter_m=value)
                with self.assertRaises(ValueError):
                    logger.TelemetryCsvWriter(io.StringIO(), "FULL", track_width_m=value)


class FullSessionTests(unittest.TestCase):
    def run_case(self, **options):
        peer = FullScenario(**options)
        raw, output = io.StringIO(), io.StringIO()
        commands = iter(["START"])
        result = logger.run_session(peer.serial, raw, output, lambda: next(commands, None),
                                    profile="FULL", monotonic=peer.clock.monotonic, sleep=peer.clock.sleep,
                                    emit=lambda _: None, startup_timeout=1.5, command_timeout=0.3,
                                    stream_timeout=0.4, cleanup_timeout=0.4)
        return peer, result, list(csv.DictReader(io.StringIO(output.getvalue())))

    def test_full_run_selects_full_profile_before_start_and_exports_speed(self):
        peer, result, rows = self.run_case()
        self.assertTrue(result.success, result.reason)
        sent = peer.serial.commands()
        self.assertIn("TELEM 20 FULL", sent)
        self.assertLess(sent.index("TELEM 20 FULL"), sent.index("START"))
        self.assertEqual(1, sent.count("START"))
        self.assertGreater(result.tracking_rows, 0)
        self.assertTrue(all("meas_l_rpm" in row and None not in row for row in rows))

    def test_full_mode_refuses_to_start_on_only_line_telemetry(self):
        peer, result, rows = self.run_case(wrong_profile=True)
        self.assertFalse(result.success)
        self.assertNotIn("START", peer.serial.commands())
        self.assertEqual([], rows)

    def test_full_fault_field_aborts_without_waiting_for_an_event(self):
        peer, result, rows = self.run_case(full_fault=True)
        self.assertFalse(result.success)
        self.assertTrue(result.stop_confirmed)
        self.assertEqual(1, peer.serial.commands().count("START"))
        faults = [row for row in rows if row["err"] == "5"]
        self.assertEqual(1, len(faults))
        self.assertEqual("0", faults[0]["tracking_valid"])

    def test_cli_defaults_to_full_before_any_serial_port_is_opened(self):
        class BeforeSerialOpen(Exception):
            pass
        with mock.patch.dict(sys.modules, {"serial": types.SimpleNamespace()}):
            with mock.patch.object(logger, "create_output_files", side_effect=BeforeSerialOpen) as outputs:
                with self.assertRaises(BeforeSerialOpen):
                    logger.main(["COM7"])
                self.assertEqual("FULL", outputs.call_args.args[1])


if __name__ == "__main__":
    unittest.main()
