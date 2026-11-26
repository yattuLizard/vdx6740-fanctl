"""Thermal policy, command validation and monitor lifecycle; no hardware I/O."""
import argparse
import collections
import contextlib
import io
import json
import pathlib
import sys
import tempfile
import types
import unittest
from unittest.mock import Mock, patch, mock_open

SOURCE = pathlib.Path(__file__).resolve().parents[1] / 'vdx6740_fanctl.py'

def module():
    result = types.ModuleType('thermal_test')
    with patch.dict(sys.modules, {'fcntl': types.ModuleType('fcntl')}):
        exec(compile(SOURCE.read_text(encoding='utf-8'), str(SOURCE), 'exec'), result.__dict__)
    return result

class Presets(unittest.TestCase):
    def setUp(self):
        self.m = module()

    def test_all_boundaries_and_just_below(self):
        for name, levels in self.m.PRESETS.items():
            for i, (temperature, rpm) in enumerate(levels):
                self.assertEqual(self.m.ThermalPolicy(name).update(temperature, 0), rpm)
                if i:
                    self.assertEqual(self.m.ThermalPolicy(name).update(temperature-0.01, 0), levels[i-1][1])

    def test_presets_increase_monotonically_and_reach_high_before_cutoff(self):
        for name, levels in self.m.PRESETS.items():
            self.assertEqual(levels[0][0], 0)
            self.assertTrue(all(2400 <= rpm <= 6000 for _, rpm in levels))
            self.assertTrue(all(a[0] < b[0] and a[1] < b[1] for a, b in zip(levels, levels[1:])))
            self.assertEqual(self.m.ThermalPolicy(name).update(54, 0), 6000)

    def test_heating_skips_bands_immediately(self):
        p = self.m.ThermalPolicy('quiet')
        self.assertEqual(p.update(30, 0), 2400)
        self.assertEqual(p.update(54, 1), 6000)

    def test_cooling_requires_two_degrees_and_continuous_thirty_seconds(self):
        p = self.m.ThermalPolicy('quiet')
        self.assertEqual(p.update(52, 0), 4000)
        self.assertEqual(p.update(51, 1), 4000)
        self.assertEqual(p.update(51, 100), 4000)
        self.assertEqual(p.update(50, 101), 4000)
        self.assertEqual(p.update(50, 130.99), 4000)
        self.assertEqual(p.update(50, 131), 3000)

    def test_cooling_timer_resets_on_temperature_bounce(self):
        p = self.m.ThermalPolicy('quiet')
        p.update(52, 0)
        p.update(50, 1)
        p.update(51, 25)
        self.assertEqual(p.update(50, 30), 4000)
        self.assertEqual(p.update(50, 59), 4000)
        self.assertEqual(p.update(50, 60), 3000)

    def test_cooling_drops_only_one_band_per_dwell(self):
        p = self.m.ThermalPolicy('quiet')
        p.update(54, 0)
        p.update(20, 1)
        self.assertEqual(p.update(20, 31), 5000)
        self.assertEqual(p.update(20, 32), 5000)
        self.assertEqual(p.update(20, 62), 4000)

    def test_hot_request_interrupts_cooling_dwell(self):
        p = self.m.ThermalPolicy('balanced')
        p.update(50, 0)
        p.update(45, 1)
        self.assertEqual(p.update(52, 2), 6000)

    def test_preset_rejects_overheat_and_invalid_temperature(self):
        for temperature in (55, 60, -1, float('nan'), float('inf')):
            with self.assertRaises(RuntimeError):
                self.m.ThermalPolicy('quiet').update(temperature, 0)

    def test_profile_switch_at_normal_boundary(self):
        self.assertEqual(self.m.profile_for(3000), 0x19)
        self.assertEqual(self.m.profile_for(3001), 0x99)

    def test_command_roundtrip_and_profile_specific_limits(self):
        for profile, duty in ((0x19, .25), (0x19, 1), (0x99, 0), (0x99, 1)):
            with patch.object(self.m.os, 'write') as write:
                self.m.send(7, [duty, duty], profile)
            fd, command = write.call_args[0]
            self.assertEqual(fd, 7)
            self.assertEqual(self.m.parse_actuator_command(command), (profile, [duty, duty]))

    def test_bad_commands_fail_closed(self):
        for command in (b'25 .2 .2', b'153 -.1 -.1', b'153 1.1 1.1', b'25 .4 .5',
                        b'0 .5 .5', b'153 nan nan', b'153 inf inf', b'25 .5', b'junk'):
            with self.assertRaises((RuntimeError, ValueError)):
                self.m.parse_actuator_command(command)

    def test_tracking_requires_twenty_samples_for_both_assemblies(self):
        recent = collections.deque([[4000, 4000]] * 19, maxlen=20)
        self.assertFalse(self.m.tracking_result(4000, recent)['within_tolerance_for_last_20_samples'])
        recent.append([4000, 4201])
        self.assertFalse(self.m.tracking_result(4000, recent)['within_tolerance_for_last_20_samples'])
        recent[-1] = [4000, 4200]
        self.assertTrue(self.m.tracking_result(4000, recent)['within_tolerance_for_last_20_samples'])

class Clock:
    def __init__(self):
        self.now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds

class MonitorLifecycle(unittest.TestCase):
    def exercise(self, temperature, seconds=120, follow=True, fixed=None,
                 sample_failure_at=None, post_restore_failure=False, platform_high_at=None,
                 restoration_read_failure=False, continuous=False):
        m = module()
        clock = Clock()
        commands, writes, events = [], [], []
        state = {'target': fixed or 2600, 'mode': 25, 'closed': False}
        initial = {0: 0x2333a3, 4: 0x83, 0x18: 7, 0x1c: 3,
                   0x38: 2, 0x7c: 1, 0x9c: 25, 0x118: 3}

        def sample():
            if sample_failure_at is not None and clock.now >= sample_failure_at and not state['closed']:
                raise RuntimeError('No valid enabled-state tachometer samples within 250ms')
            if state['closed'] and post_restore_failure:
                raise RuntimeError('Missing/abnormal temperature sensor')
            temps = temperature(clock.now)
            rpm = state['target'] if follow else 3000
            return temps, [rpm, rpm]

        def send(fd, duties, mode):
            self.assertEqual(len(duties), 2)
            self.assertEqual(duties[0], duties[1])
            m.parse_actuator_command(('%d %s %s' % (mode, duties[0], duties[1])).encode())
            commands.append((clock.now, mode, duties[0]))
            state['mode'] = mode

        def emit(event, **values):
            events.append(dict(values, event=event))
            if event == 'target_change':
                state['target'] = values['target']

        def regwrite(offset, value):
            writes.append((offset, value))
            if offset == 0x9c:
                state['mode'] = value

        def close(fd):
            if fd == 11:
                state['closed'] = True

        def registers():
            if state['closed'] and restoration_read_failure:
                raise RuntimeError('Restoration register read failed')
            regs = dict(initial)
            regs[0x9c] = (153 if platform_high_at is not None and clock.now >= platform_high_at
                          else state['mode'])
            return regs

        args = argparse.Namespace(rpm=fixed, preset=None if fixed else 'balanced',
                                  calibrate=False, seconds=seconds, continuous=continuous)
        fake_fcntl = types.SimpleNamespace(LOCK_EX=1, LOCK_NB=2, flock=Mock())
        failure = None
        with contextlib.ExitStack() as stack:
            for name, value in [('sample', sample), ('validate_board', lambda regs: None),
                                ('registers', registers),
                                ('send', send), ('emit', emit), ('write_register', regwrite),
                                ('fcntl', fake_fcntl)]:
                stack.enter_context(patch.object(m, name, value))
            stack.enter_context(patch.object(m.time, 'monotonic', clock.monotonic))
            stack.enter_context(patch.object(m.time, 'sleep', clock.sleep))
            stack.enter_context(patch('builtins.open', mock_open()))
            stack.enter_context(patch.object(m.os, 'pipe', return_value=(10, 11)))
            stack.enter_context(patch.object(m.os, 'fork', return_value=123, create=True))
            stack.enter_context(patch.object(m.os, 'close', side_effect=close))
            stack.enter_context(patch.object(m.os, 'waitpid', return_value=(123, 0)))
            packet_write = stack.enter_context(patch.object(m.os, 'write'))
            try:
                m.run(args)
            except RuntimeError as error:
                failure = str(error)
        return failure, events, commands, writes, packet_write

    def test_hottest_sensor_controls_target_and_switches_both_directions(self):
        def temperature(t):
            return [30, 30, 30, 48 if 10 <= t < 20 else 40]
        error, events, commands, writes, _ = self.exercise(temperature)
        self.assertIsNone(error)
        changes = [(x['target'], x['seconds']) for x in events if x['event'] == 'target_change']
        self.assertEqual(changes, [(2600, 0), (4000, 10), (3000, 50), (2600, 81)])
        self.assertIn(153, [x[1] for x in commands])
        self.assertEqual(commands[-1][1], 25)
        self.assertEqual(writes[-2:], [(0x118, 3), (0x9c, 25)])

    def test_overheat_aborts_before_target_selection_and_requests_high(self):
        error, events, _, writes, packet = self.exercise(lambda t: [30, 55 if t >= 10 else 40, 30, 30])
        self.assertIn('Temperature reached 55', error)
        self.assertEqual(writes[-2:], [(0x118, 3), (0x9c, 153)])
        packet.assert_called_with(11, b'abort\n')

    def test_sensor_timeout_requests_high(self):
        error, _, _, writes, packet = self.exercise(lambda t: [40] * 4, sample_failure_at=10)
        self.assertIn('250ms', error)
        self.assertEqual(writes[-1], (0x9c, 153))
        packet.assert_called_with(11, b'abort\n')

    def test_unattainable_thermal_target_fails_after_settling(self):
        error, events, _, writes, _ = self.exercise(lambda t: [50] * 4, follow=False)
        self.assertIn('not held after settling', error)
        self.assertTrue(any(x['event'] == 'tracking_failure' for x in events))
        self.assertEqual(writes[-1], (0x9c, 153))

    def test_short_thermal_lease_reports_settling_without_false_tracking_success(self):
        error, events, _, _, _ = self.exercise(lambda t: [50] * 4, seconds=30, follow=False)
        self.assertIsNone(error)
        result = next(x for x in events if x['event'] == 'thermal_result')
        self.assertEqual(result['state'], 'settling')
        self.assertFalse(result['within_tolerance_for_last_20_samples'])

    def test_fixed_rpm_mode_still_requires_tracking_and_stops_cleanly(self):
        error, events, _, _, packet = self.exercise(lambda t: [40] * 4, fixed=2400)
        self.assertIsNone(error)
        self.assertTrue(next(x for x in events if x['event'] == 'tracking_result')['within_tolerance_for_last_20_samples'])
        packet.assert_called_with(11, b'stop\n')

    def test_fixed_rpm_tracking_failure_still_aborts_high(self):
        error, _, _, writes, packet = self.exercise(lambda t: [40] * 4, fixed=4000, follow=False)
        self.assertIn('Target was not held', error)
        self.assertEqual(writes[-1], (0x9c, 153))
        packet.assert_called_with(11, b'abort\n')

    def test_low_profile_yields_to_platform_high_request(self):
        error, _, _, writes, packet = self.exercise(lambda t: [40] * 4, platform_high_at=10)
        self.assertIn('changed fan mode', error)
        self.assertEqual(writes[-1], (0x9c, 153))
        packet.assert_called_with(11, b'abort\n')

    def test_post_restore_sensor_failure_reapplies_high(self):
        error, _, _, writes, _ = self.exercise(lambda t: [40] * 4, post_restore_failure=True)
        self.assertIn('temperature sensor', error)
        self.assertEqual(writes[-2:], [(0x118, 3), (0x9c, 153)])

    def test_restoration_register_read_failure_reapplies_high(self):
        error, _, _, writes, _ = self.exercise(lambda t: [40] * 4, restoration_read_failure=True)
        self.assertIn('Restoration register read failed', error)
        self.assertEqual(writes[-2:], [(0x118, 3), (0x9c, 153)])

    def test_continuous_runs_past_default_duration_and_aborts_on_sensor_loss(self):
        error, _, commands, writes, _ = self.exercise(lambda t: [40] * 4,
                                                     continuous=True, sample_failure_at=150)
        self.assertIn('250ms', error)
        self.assertGreater(commands[-1][0], 120)
        self.assertEqual(writes[-1], (0x9c, 153))

class ActuatorTransitions(unittest.TestCase):
    def test_profile_changes_enable_both_fans_before_switching(self):
        m = module()
        clock = Clock()
        commands = iter([b'153 .5 .5\n', b'25 .5 .5\n', b'stop\n'])
        writes = []
        polls = [0]

        def select(read, write, error, timeout):
            # Each new command is delivered at the end of a full cycle.
            clock.sleep(timeout)
            polls[0] += 1
            ready = polls[0] % 2 == 0
            return (read if ready else [], [], [])

        class Exit(Exception):
            pass

        with patch.object(m.time, 'monotonic', clock.monotonic), \
             patch.object(m.select, 'select', side_effect=select), \
             patch.object(m.os, 'read', side_effect=lambda fd, n: next(commands)), \
             patch.object(m.os, 'close'), patch.object(m.os, '_exit', side_effect=Exit), \
             patch.object(m, 'write_register', side_effect=lambda offset, value: writes.append((offset, value))):
            with self.assertRaises(Exit):
                m.actuator(10, 30, 25)
        profiles = [i for i, item in enumerate(writes)
                    if item[0] == 0x9c and i and writes[i-1] == (0x118, 3)]
        self.assertEqual([writes[i][1] for i in profiles], [25, 153, 25, 25])
        # First entry and the two strategy changes always enable both first.
        for i in profiles[:3]:
            self.assertEqual(writes[i-1], (0x118, 3))
        upper_start, lower_start = profiles[1], profiles[2]
        self.assertFalse(any(offset == 0x118 and value != 3 for offset, value in writes[upper_start:lower_start]))

    def test_eof_invalid_packet_and_missing_heartbeat_restore_high(self):
        for duration, incoming in ((30, b''), (30, b'153 nan nan\n'), (30, None), (None, None)):
            m = module()
            clock = Clock()
            writes = []
            def select(read, write, error, timeout):
                if incoming is None:
                    clock.sleep(timeout)
                    return [], [], []
                return read, [], []
            class Exit(Exception):
                pass
            with patch.object(m.time, 'monotonic', clock.monotonic), \
                 patch.object(m.select, 'select', side_effect=select), \
                 patch.object(m.os, 'read', return_value=incoming), \
                 patch.object(m.os, 'close'), patch.object(m.os, '_exit', side_effect=Exit) as exited, \
                 patch.object(m, 'emit'), \
                 patch.object(m, 'write_register', side_effect=lambda offset, value: writes.append((offset, value))):
                with self.assertRaises(Exit):
                    m.actuator(10, duration, 25)
            exited.assert_called_once_with(2)
            self.assertEqual(writes[-2:], [(0x118, 3), (0x9c, 153)])
            if incoming is None:
                self.assertGreaterEqual(clock.now, 6)
                self.assertLess(clock.now, 6.1)

    def test_list_presets_does_not_access_hardware(self):
        m = module()
        stream = io.StringIO()
        with patch.object(sys, 'argv', ['fanctl', '--list-presets']), \
             patch.object(m, 'run', side_effect=AssertionError('hardware access')), \
             contextlib.redirect_stdout(stream):
            self.assertEqual(m.main(), 0)
        self.assertEqual(set(json.loads(stream.getvalue())['presets']), {'quiet', 'balanced', 'cooling'})

class ContinuousStartup(unittest.TestCase):
    def test_continuous_cli_requires_a_preset_and_excludes_seconds(self):
        m = module()
        for args in (['--continuous'], ['--rpm', '3000', '--continuous'],
                     ['--preset', 'quiet', '--continuous', '--seconds', '120'],
                     ['--preset', 'quiet', '--boot-wait', '10']):
            with patch.object(sys, 'argv', ['fanctl'] + args), \
                 contextlib.redirect_stderr(io.StringIO()), patch.object(m, 'run') as run:
                with self.assertRaises(SystemExit) as error:
                    m.main()
                self.assertEqual(error.exception.code, 2)
                run.assert_not_called()

    def test_continuous_cli_waits_before_starting(self):
        m = module()
        order = []
        with patch.object(sys, 'argv', ['fanctl', '--preset', 'quiet', '--continuous', '--boot-wait', '300']), \
             patch.object(m.signal, 'SIGHUP', 1, create=True), \
             patch.object(m.signal, 'signal'), \
             patch.object(m, 'wait_ready', side_effect=lambda seconds: order.append(('wait', seconds))), \
             patch.object(m, 'run', side_effect=lambda args: order.append(('run', args.continuous)) or 0):
            self.assertEqual(m.main(), 0)
        self.assertEqual(order, [('wait', 300), ('run', True)])

    def test_boot_wait_is_read_only_and_accepts_normal_after_platform_high(self):
        m, clock = module(), Clock()
        baseline = {0: 0x2333a3, 4: 0x83, 0x18: 7, 0x9c: 25, 0x118: 3}
        high = dict(baseline)
        high[0x9c] = 153
        with patch.object(m, 'registers', side_effect=[high, baseline]), \
             patch('builtins.open', mock_open(read_data='Debug Level : 0')), \
             patch.object(m, 'sample', return_value=([41, 50, 38, 48], [3017, 2989])), \
             patch.object(m.time, 'monotonic', clock.monotonic), \
             patch.object(m.time, 'sleep', clock.sleep), \
             patch.object(m, 'emit'), patch.object(m, 'write_register') as write:
            m.wait_ready(300)
        self.assertEqual(clock.now, 5)
        write.assert_not_called()

    def test_boot_wait_timeout_never_writes(self):
        m, clock = module(), Clock()
        with patch.object(m, 'registers', side_effect=RuntimeError('Not ready')), \
             patch.object(m.time, 'monotonic', clock.monotonic), \
             patch.object(m.time, 'sleep', clock.sleep), \
             patch.object(m, 'emit'), patch.object(m, 'write_register') as write:
            with self.assertRaisesRegex(RuntimeError, 'deadline exceeded'):
                m.wait_ready(10)
        self.assertEqual(clock.now, 10)
        write.assert_not_called()

    def test_boot_wait_does_not_retry_an_unverified_board_or_interrupt(self):
        m = module()
        for error in (m.UnsupportedBoardError('Wrong board'), m.ControllerInterrupted('Stop')):
            with patch.object(m, 'registers', side_effect=error), \
                 patch.object(m.time, 'sleep') as sleep:
                with self.assertRaises(type(error)):
                    m.wait_ready(300)
                sleep.assert_not_called()

    def test_json_log_contains_the_same_event_as_stdout(self):
        m = module()
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory) / 'fan.jsonl'
            stream = io.StringIO()
            try:
                m.configure_logging(str(path))
                with contextlib.redirect_stdout(stream):
                    m.emit('test', target=3000)
                self.assertEqual(json.loads(path.read_text()), json.loads(stream.getvalue()))
            finally:
                for handler in list(m.LOG.handlers):
                    handler.close()
                    m.LOG.removeHandler(handler)

if __name__ == '__main__':
    unittest.main()
