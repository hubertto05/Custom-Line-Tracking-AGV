"""Host-only tests for selectable rate and complete 10 ms LINE capture."""
import csv
import io
import unittest
from unittest import mock
from test_agv_line_run import logger, Scenario, frame


class FastScenario(Scenario):
    def respond(self, command, serial):
        if command == 'START':
            serial.queue('#OK START', delay=0.001)
            for i in range(250):
                serial.queue(frame(t_ms=1000 + i * 10, state=7, error=i - 125),
                             delay=0.01 + i * 0.01)
            serial.queue(frame(t_ms=3500, state=10), delay=2.51)
            serial.queue('#EVT,3500,STATE,DONE', delay=2.52)
        else:
            super().respond(command, serial)


class RateCapture(unittest.TestCase):
    def test_all_250_moving_samples_preserved_at_10ms_with_partial_reads(self):
        scenario = FastScenario()
        scenario.serial.max_chunk = 7
        raw, output = io.StringIO(), io.StringIO()
        commands = iter(['START'])
        result = logger.run_session(
            scenario.serial, raw, output, lambda: next(commands, None),
            monotonic=scenario.clock.monotonic, sleep=scenario.clock.sleep,
            emit=lambda _: None, telemetry_hz=100,
            command_timeout=0.3, stream_timeout=0.4, cleanup_timeout=0.4)
        self.assertTrue(result.success, result.reason)
        self.assertTrue(result.stop_confirmed)
        self.assertIn('TELEM 100 LINE', scenario.serial.commands())
        moving = [r for r in csv.DictReader(io.StringIO(output.getvalue()))
                  if r['tracking_valid'] == '1']
        self.assertEqual(250, len(moving))
        self.assertEqual(list(range(1000, 3500, 10)), [int(r['t_ms']) for r in moving])
        self.assertEqual('-1.25', moving[0]['e_pd_mm'])
        self.assertEqual('1.24', moving[-1]['e_pd_mm'])

    def test_full_100_rejected_before_serial_is_imported_or_files_created(self):
        with mock.patch.object(logger, 'create_output_files') as create:
            with self.assertRaises(SystemExit) as error:
                logger.main(['COM10', '--profile', 'FULL', '--hz', '100'])
            self.assertEqual(2, error.exception.code)
            create.assert_not_called()

    def test_bad_rates_rejected(self):
        for rate in (0, -1, 101, 20.5, True):
            with self.subTest(rate=rate), self.assertRaises(ValueError):
                logger.validate_rate('LINE', rate)

    def test_supported_bounds(self):
        for profile, rate in [('LINE', 1), ('LINE', 100), ('FULL', 1), ('FULL', 25)]:
            logger.validate_rate(profile, rate)

    def test_invalid_library_rate_never_touches_serial(self):
        serial = mock.Mock()
        with self.assertRaises(ValueError):
            logger.run_session(serial, io.StringIO(), io.StringIO(), lambda: None,
                               telemetry_hz=101)
        serial.assert_not_called()
        self.assertEqual([], serial.mock_calls)


if __name__ == '__main__':
    unittest.main()
