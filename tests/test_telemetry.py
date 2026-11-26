"""Off-device checks of invalid telemetry and thermal guards; no hardware I/O."""
import pathlib
import sys
import types
import unittest
from unittest.mock import patch

SOURCE = pathlib.Path(__file__).resolve().parents[1] / 'vdx6740_fanctl.py'
TEMPS = b'Sensor State Centigrade Fahrenheit\n 1 Ok 41 105\n 2 Ok 50 122\n 3 Ok 38 100\n 4 Ok 48 118\n'

class TelemetryGuards(unittest.TestCase):
    def setUp(self):
        self.module = types.ModuleType('fanctl_sync_test')
        # Windows host has no fcntl; these tests never exercise actuator I/O.
        with patch.dict(sys.modules, {'fcntl': types.ModuleType('fcntl')}):
            exec(compile(SOURCE.read_text(), str(SOURCE), 'exec'), self.module.__dict__)
        self.frame = {0x118: 3, 0x100: 0x006f7070, 0x104: 0x00707170}

    def measure(self, frame):
        with patch.object(self.module, 'registers', return_value=frame), \
             patch.object(self.module.subprocess, 'check_output', return_value=TEMPS):
            return self.module.sample()

    def test_firmware_conversion_matches_observed_baseline(self):
        temps, fans = self.measure(self.frame)
        self.assertEqual(fans, [3017, 2989])
        self.assertEqual(temps, [41, 50, 38, 48])

    def test_disabled_frame_is_never_accepted(self):
        self.frame[0x118] = 0
        with self.assertRaisesRegex(RuntimeError, 'No valid'):
            self.measure(self.frame)

    def test_all_ff_counter_is_never_converted_to_plausible_rpm(self):
        self.frame[0x100] = 0xffffff
        with self.assertRaisesRegex(RuntimeError, 'No valid'):
            self.measure(self.frame)

    def test_one_bad_rotor_invalidates_the_sample(self):
        self.frame[0x104] = 0x0070ff70
        with self.assertRaisesRegex(RuntimeError, 'No valid'):
            self.measure(self.frame)

    def test_real_slow_rotor_triggers_floor(self):
        self.frame[0x104] = 0x0070c870  # Real valid count 200 => 1689 RPM.
        with self.assertRaisesRegex(RuntimeError, 'Fan RPM below'):
            self.measure(self.frame)

    def test_one_valid_slow_sample_is_not_hidden_by_median(self):
        slow = dict(self.frame, **{})
        slow[0x104] = 0x0070c870
        with patch.object(self.module, 'registers', side_effect=[self.frame, slow, self.frame]), \
             patch.object(self.module.subprocess, 'check_output', return_value=TEMPS):
            with self.assertRaisesRegex(RuntimeError, 'Fan RPM below'):
                self.module.sample()

    def test_register_read_deadline_prevents_unbounded_io(self):
        timeout = self.module.subprocess.TimeoutExpired('cat', 0.01)
        with patch.object(self.module.subprocess, 'check_output', side_effect=timeout):
            with self.assertRaisesRegex(RuntimeError, 'deadline exceeded'):
                self.module.registers(deadline=self.module.time.monotonic()+0.01)

    def test_temperature_limit_is_inclusive(self):
        with self.assertRaisesRegex(RuntimeError, 'Temperature reached'):
            self.module.guard([41, 55, 38, 48], [2401, 2399])

    def test_missing_temperature_fails(self):
        with patch.object(self.module.subprocess, 'check_output', return_value=b'No sensor data'):
            with self.assertRaisesRegex(RuntimeError, 'temperature'):
                self.module.sample()

    def test_normal_and_debug_grid_register_formats_agree(self):
        expected = {0: 0x2333a3, 4: 0x83, 0x18: 7, 0x1c: 3,
                    0x38: 2, 0x7c: 1, 0x9c: 0x19, 0x118: 3}
        normal = '\n'.join('%x:Example %08x' % item for item in sorted(expected.items()))
        grid = '\n'.join('0x%x: %s' % (0xffec000000+row,
                            ' '.join('%08x' % expected.get(row+4*i, 0) for i in range(4)))
                         for row in range(0, 0x120, 16))
        for raw in (normal, grid):
            with patch.object(self.module.subprocess, 'check_output', return_value=raw.encode()):
                result = self.module.registers()
                self.assertEqual({key: result[key] for key in expected}, expected)

    def test_incomplete_register_snapshot_fails_after_bounded_retries(self):
        with patch.object(self.module.subprocess, 'check_output', return_value=b'No data'), \
             patch.object(self.module.time, 'sleep'), patch.object(self.module, 'emit') as emitted:
            with self.assertRaisesRegex(RuntimeError, 'Incomplete FPGA'):
                self.module.registers()
            self.assertEqual(emitted.call_count, 5)

if __name__ == '__main__':
    unittest.main()
