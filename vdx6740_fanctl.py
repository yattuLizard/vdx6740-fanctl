#!/usr/local/python/3.3.2/bin/python3
"""Experimental VDX6740 / NOS 6.0.2h fan controller. No startup installation.

The controller measures real tachometer RPM. Below normal speed it modulates
fan-enable bits at 20 Hz; above normal speed it alternates standard low/high
modes while keeping both fan assemblies enabled. This experimental modulation
method is not a vendor-supported continuous-PWM interface. Verified board only.
Default command is read-only status. --continuous opts into persistent thermal
operation; the independent heartbeat watchdog remains active in this mode.
--preset selects a temperature-driven target; --rpm keeps a fixed target.
Temperature presets are initial engineering settings, not thermal certification.

Telemetry is sampled passively only while both enable bits are ON, rejecting
0xff counter samples. Standard NOS fan-status commands may still report a
transient Below-minimum warning during modulation. Their alarm settings are
not changed. This controller instead enforces live valid-tach and temperature
limits; this experimental distinction requires explicit operational approval.
"""
import argparse
import collections
try:
    import fcntl
except ImportError:
    fcntl = None  # Allows hardware-free --list-presets on a development PC.
import json
import logging
import logging.handlers
import os
import re
import select
import signal
import subprocess
import sys
import time

FPGA = '/proc/system/fpga'
WRITE = '/proc/system/fpga_reg'
DEBUG = '/proc/system/dbg_lvl'
PERIOD = 0.05
TEMP_LIMIT = 55
FAN_FLOOR = 1800
HEARTBEAT_LIMIT = 6.0
LOG = None
LOG_PATH = None
THERMAL_HYSTERESIS = 2
THERMAL_COOLDOWN = 30.0
THERMAL_SETTLE = 65.0
PRESETS = {
    'quiet': ((0, 2400), (48, 2600), (50, 3000), (52, 4000),
              (53, 5000), (54, 6000)),
    'balanced': ((0, 2600), (45, 3000), (48, 4000), (50, 5000), (52, 6000)),
    'cooling': ((0, 3000), (42, 4000), (46, 5000), (49, 6000)),
}

class UnsupportedBoardError(RuntimeError):
    pass

class ControllerInterrupted(RuntimeError):
    pass

def configure_logging(path):
    global LOG, LOG_PATH
    logger = logging.getLogger('vdx6740-fanctl')
    for handler in list(logger.handlers):
        handler.close()
        logger.removeHandler(handler)
    handler = logging.handlers.RotatingFileHandler(path, maxBytes=1048576,
                                                  backupCount=2)
    handler.setFormatter(logging.Formatter('%(message)s'))
    logger.addHandler(handler)
    logger.setLevel(logging.INFO)
    logger.propagate = False
    LOG, LOG_PATH = logger, path

def wait_ready(seconds):
    """Read-only boot readiness wait; never force a platform high state lower."""
    deadline = time.monotonic() + seconds
    while True:
        try:
            regs = registers()
            validate_board(regs)
            temps, fans = sample()
            guard(temps, fans)
            emit('boot_ready', temperatures=temps, rpm=fans)
            return
        except (UnsupportedBoardError, ControllerInterrupted):
            raise
        except Exception as error:
            if time.monotonic() >= deadline:
                raise RuntimeError('Boot readiness deadline exceeded: %s' % error)
            emit('boot_wait', reason=str(error))
            time.sleep(min(5, max(0, deadline-time.monotonic())))

class ThermalPolicy:
    """Immediate increases; one-band decreases after continuous cool dwell."""
    def __init__(self, preset):
        self.levels = PRESETS[preset]
        self.index = None
        self.cool_since = None

    def update(self, temperature, now):
        if not 0 <= temperature < TEMP_LIMIT:
            raise RuntimeError('Temperature outside preset operating range')
        wanted = max(i for i, point in enumerate(self.levels) if temperature >= point[0])
        if self.index is None or wanted > self.index:
            self.index = wanted
            self.cool_since = None
        elif wanted < self.index and temperature <= self.levels[self.index][0] - THERMAL_HYSTERESIS:
            if self.cool_since is None:
                self.cool_since = now
            if now - self.cool_since >= THERMAL_COOLDOWN:
                self.index -= 1
                self.cool_since = None
        else:
            self.cool_since = None
        return self.levels[self.index][1]

def profile_for(target):
    return 0x99 if target > 3000 else 0x19

def parse_actuator_command(line):
    parts = line.decode('ascii').split()
    if len(parts) != 3:
        raise RuntimeError('Invalid actuator command')
    profile = int(parts[0])
    duties = [float(x) for x in parts[1:]]
    lower = 0.0 if profile == 0x99 else 0.25
    if (profile not in (0x19, 0x99) or duties[0] != duties[1] or
            not all(lower <= x <= 1.0 for x in duties)):
        raise RuntimeError('Invalid profile/duty command')
    return profile, duties

def tracking_result(target, recent):
    tolerance = max(120, int(target * 0.05))
    tracked = len(recent) == 20 and all(abs(v-target) <= tolerance for pair in recent for v in pair)
    return dict(target=target, tolerance_rpm=tolerance,
                within_tolerance_for_last_20_samples=tracked,
                min_rpm=[min(x[i] for x in recent) for i in range(2)] if recent else None,
                max_rpm=[max(x[i] for x in recent) for i in range(2)] if recent else None,
                mean_rpm=[round(sum(x[i] for x in recent)/len(recent), 1)
                          for i in range(2)] if recent else None)

def emit(event, **values):
    values['event'] = event
    line = json.dumps(values, sort_keys=True)
    print(line, flush=True)
    if LOG is not None:
        LOG.info(line)

def registers(deadline=None):
    required = (0, 4, 0x18, 0x1c, 0x38, 0x7c, 0x9c, 0x118)
    for retry in range(5):
        timeout = 4 if deadline is None else min(4, deadline-time.monotonic())
        if timeout <= 0:
            raise RuntimeError('FPGA register read deadline exceeded')
        try:
            raw = subprocess.check_output(['cat', FPGA], timeout=timeout).decode('ascii')
        except subprocess.TimeoutExpired:
            raise RuntimeError('FPGA register read deadline exceeded')
        if deadline is not None and time.monotonic() > deadline:
            raise RuntimeError('FPGA register read deadline exceeded')
        values = dict((int(line.split(':', 1)[0], 16), int(line.split()[-1], 16))
                      for line in raw.splitlines() if re.match(r'^[0-9a-f]+:', line))
        rows = []
        for line in raw.splitlines():
            if re.match(r'^0x[0-9a-f]+:', line):
                address, words = line.split(':', 1)
                words = words.split()
                if len(words) == 4 and all(re.match(r'^[0-9a-f]{8}$', word) for word in words):
                    rows.append((int(address, 16), words))
        if rows:
            base = min(address for address, words in rows)
            for address, words in rows:
                for i, word in enumerate(words):
                    values[address-base+4*i] = int(word, 16)
        if all(offset in values for offset in required):
            return values
        emit('register_read_retry', retry=retry, prefix=raw[:160])
        delay = 0.013 + retry * 0.007
        if deadline is not None:
            delay = min(delay, max(0, deadline-time.monotonic()))
        time.sleep(delay)
    raise RuntimeError('Incomplete FPGA register telemetry; refusing to continue')

def write_register(offset, value):
    if offset not in (0x9c, 0x118):
        raise ValueError('Only verified fan registers may be written')
    try:
        with open(DEBUG, 'w') as handle:
            handle.write('0xdbf\n')
        with open(WRITE, 'w') as handle:
            handle.write('0x%x 0x%x\n' % (offset, value))
    finally:
        with open(DEBUG, 'w') as handle:
            handle.write('0x0\n')

def sample():
    raw_temp = subprocess.check_output(['/fabos/bin/tempshow'], timeout=4).decode('ascii')
    temps = [int(x) for x in re.findall(r'^\s*\d+\s+Ok\s+(\d+)\s+', raw_temp, re.M)]
    if len(temps) != 4:
        raise RuntimeError('Missing/abnormal temperature sensor')
    readings = []
    deadline = time.monotonic() + 0.25
    while time.monotonic() < deadline:
        regs = registers(deadline=deadline)
        counts = [[(regs.get(offset, 0xffffff) >> shift) & 255
                   for shift in (0, 8, 16)] for offset in (0x100, 0x104)]
        if regs.get(0x118) == 3 and all(0 < n < 255 for group in counts for n in group):
            measured = [[int(1351320 // (n * 4)) | 1 for n in group] for group in counts]
            if any(value < FAN_FLOOR for group in measured for value in group):
                raise RuntimeError('Fan RPM below %d in a valid sample' % FAN_FLOOR)
            readings.append(measured)
            if len(readings) == 3:
                break
        time.sleep(0.0013)
    if len(readings) != 3:
        raise RuntimeError('No valid enabled-state tachometer samples within 250ms')
    # Same conversion constant as hil_castor_get_all_sensor. Protect all 6 rotors.
    rotor_rpm = [[sorted(frame[group][rotor] for frame in readings)[1]
                  for rotor in range(3)] for group in range(2)]
    fans = [min(group) for group in rotor_rpm]
    return temps, fans

def guard(temps, fans):
    if max(temps) >= TEMP_LIMIT:
        raise RuntimeError('Temperature reached %d C' % max(temps))
    if min(fans) < FAN_FLOOR:
        raise RuntimeError('Fan RPM below %d: %s' % (FAN_FLOOR, fans))

def validate_board(regs):
    if regs.get(4) != 0x83 or regs.get(0x18) != 7 or regs.get(0) != 0x002333a3:
        raise UnsupportedBoardError('Unverified board or FPGA version; refusing writes')
    if regs.get(0x9c) != 0x19 or regs.get(0x118) != 3:
        raise RuntimeError('Start only from normal speed with both fans enabled')
    with open(DEBUG) as handle:
        if handle.read().strip() != 'Debug Level : 0':
            raise RuntimeError('Another diagnostic operation may be active')

def actuator(read_fd, duration, mode):
    """Independent actuator/watchdog. EOF/stale heartbeat => enabled + high."""
    pending = (mode, [1.0, 1.0])
    data = b''
    last_heartbeat = time.monotonic()
    expires = last_heartbeat + duration + 8 if duration is not None else None
    clean = False
    last_mask = None

    def mask(value):
        nonlocal last_mask
        if value != last_mask:
            if mode == 0x99:
                if last_mask is None:
                    write_register(0x118, 3)
                write_register(0x9c, 0x99 if value == 3 else 0x19)
            else:
                write_register(0x118, value)
            last_mask = value

    def wait_until(deadline):
        nonlocal pending, data, last_heartbeat, clean
        while True:
            now = time.monotonic()
            if ((expires is not None and now >= expires) or
                    now - last_heartbeat >= HEARTBEAT_LIMIT):
                raise RuntimeError('Actuator lease/heartbeat expired')
            timeout = max(0, min(deadline - now, HEARTBEAT_LIMIT - (now-last_heartbeat)))
            ready, _, _ = select.select([read_fd], [], [], timeout)
            if ready:
                chunk = os.read(read_fd, 4096)
                if not chunk:
                    raise RuntimeError('Monitor process disappeared')
                data += chunk
                while b'\n' in data:
                    line, data = data.split(b'\n', 1)
                    if line == b'stop':
                        clean = True
                        return False
                    if line == b'abort':
                        raise RuntimeError('Monitor requested emergency cooling')
                    pending = parse_actuator_command(line)
                    last_heartbeat = time.monotonic()
            if time.monotonic() >= deadline:
                return True

    try:
        if LOG_PATH:
            # Separate rotation streams prevent parent/child rollover races.
            configure_logging(LOG_PATH + '.watchdog')
        running = True
        overruns = 0
        while running:
            start = time.monotonic()
            requested_mode, duties = pending
            if requested_mode != mode or last_mask is None:
                # Change strategy only at a cycle boundary, with both fans ON.
                write_register(0x118, 3)
                write_register(0x9c, requested_mode)
                mode = requested_mode
                last_mask = 3
            mask(3)
            for cutoff in sorted(set(duties)):
                running = wait_until(start + PERIOD * cutoff)
                if not running:
                    break
                value = sum(1 << i for i in range(2) if duties[i] > cutoff)
                if cutoff < 1.0:
                    mask(value)
            if running:
                running = wait_until(start + PERIOD)
            late = time.monotonic() - start > PERIOD * 1.5
            overruns = overruns + 1 if late else max(0, overruns-1)
            if overruns >= 10:
                raise RuntimeError('Actuator timing is unreliable')
    except BaseException as error:
        emit('actuator_failure', reason=str(error))
    finally:
        write_register(0x118, 3)
        write_register(0x9c, 0x19 if clean else 0x99)
        os.close(read_fd)
        os._exit(0 if clean else 2)

def send(fd, duties, mode):
    os.write(fd, ('%d %.5f %.5f\n' % (mode, duties[0], duties[1])).encode('ascii'))

def initial_duty(target, mode):
    if mode == 0x99:
        return max(0.0, min(1.0, (target-3000) / 3000.0))
    points = ((2050, 0.3), (2267, 0.4), (2610, 0.6), (2840, 0.8), (3000, 1.0))
    for (low, duty_low), (high, duty_high) in zip(points, points[1:]):
        if low <= target <= high:
            return duty_low + (target-low) * (duty_high-duty_low) / (high-low)
    return 1.0

def run(args):
    regs = registers()
    temps, fans = sample()
    emit('status', temperatures=temps, rpm=fans, enable=regs.get(0x118), pwm=regs.get(0x9c))
    if args.rpm is None and not args.calibrate and args.preset is None:
        return 0
    validate_board(regs)
    guard(temps, fans)
    if fcntl is None:
        raise RuntimeError('Fan control requires Linux fcntl support')
    policy = ThermalPolicy(args.preset) if args.preset else None
    target = policy.update(max(temps), 0.0) if policy else args.rpm
    lock = open('/var/tmp/vdx6740-fanctl.lock', 'a')
    fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    seconds = None if getattr(args, 'continuous', False) else (60 if args.calibrate else args.seconds)
    mode = profile_for(target) if target is not None else 0x19
    read_fd, write_fd = os.pipe()
    worker = os.fork()
    if worker == 0:
        os.close(write_fd)
        actuator(read_fd, seconds, mode)
    os.close(read_fd)
    success = False
    duty = 1.0 if args.calibrate else initial_duty(target, mode)
    duties = [duty, duty]
    filtered = [float(x) for x in fans]
    recent = collections.deque(maxlen=20)
    started = time.monotonic()
    last_log = -100
    last_control = -100
    target_started = 0.0
    try:
        send(write_fd, duties, mode)
        if policy:
            emit('target_change', target=target, preset=args.preset,
                 control_temperature=max(temps), seconds=0.0)
        while seconds is None or time.monotonic() - started < seconds:
            tick = time.monotonic()
            elapsed = tick - started
            temps, fans = sample()
            guard(temps, fans)
            current = registers()
            allowed_modes = (0x19, 0x99) if mode == 0x99 else (0x19,)
            if current.get(0x9c) not in allowed_modes:
                # Low-speed control always yields to a platform high request.
                raise RuntimeError('Platform/another controller changed fan mode')
            if (current.get(0x1c) != regs.get(0x1c) or
                    current.get(0x7c) != regs.get(0x7c) or
                    current.get(0x38) != regs.get(0x38)):
                raise RuntimeError('Fan/airflow/power topology changed: old=%s current=%s' %
                                   ([regs.get(x) for x in (0x1c,0x7c,0x38)],
                                    [current.get(x) for x in (0x1c,0x7c,0x38)]))
            if policy:
                updated = policy.update(max(temps), elapsed)
                if updated != target:
                    target = updated
                    mode = profile_for(target)
                    duty = initial_duty(target, mode)
                    duties = [duty, duty]
                    filtered[0] = sum(fans) / 2.0
                    target_started = elapsed
                    last_control = elapsed
                    recent.clear()
                    emit('target_change', target=target, preset=args.preset,
                         control_temperature=max(temps), seconds=round(elapsed, 1))
            if args.calibrate:
                duty = (0.8, 0.6, 0.4, 0.3)[min(3, int(elapsed // 15))]
                duties = [duty, duty]
            elif elapsed-target_started > 5 and elapsed-last_control >= 5:
                measured = sum(fans) / 2.0
                filtered[0] = 0.5 * measured + 0.5 * filtered[0]
                error = target - filtered[0]
                if abs(error) > 40:
                    change = max(-0.025, min(0.025, error * 0.00005))
                    lower = 0.0 if mode == 0x99 else 0.25
                    duty = max(lower, min(1.0, duties[0] + change))
                    duties = [duty, duty]
                last_control = elapsed
            if target is not None and elapsed-target_started > 5:
                recent.append(list(fans))
            if policy and elapsed-target_started >= THERMAL_SETTLE and len(recent) == 20:
                result = tracking_result(target, recent)
                if not result['within_tolerance_for_last_20_samples']:
                    emit('tracking_failure', **result)
                    raise RuntimeError('Thermal target was not held after settling')
            send(write_fd, duties, mode)
            if elapsed - last_log >= 5:
                emit('sample', seconds=round(elapsed, 1), rpm=fans, temperatures=temps,
                     duty=[round(x, 4) for x in duties], target=target, profile=mode,
                     preset=args.preset, control_temperature=max(temps),
                     strategy='low_high' if mode == 0x99 else 'enable_pwm')
                last_log = elapsed
            time.sleep(max(0, 1 - (time.monotonic() - tick)))
        if target is not None:
            result = tracking_result(target, recent)
            if policy:
                emit('thermal_result', preset=args.preset,
                     state='tracking' if result['within_tolerance_for_last_20_samples'] else 'settling',
                     **result)
            else:
                emit('tracking_result', **result)
            if not policy and not result['within_tolerance_for_last_20_samples']:
                raise RuntimeError('Target was not held; no success is claimed')
        success = True
    finally:
        try:
            try:
                os.write(write_fd, b'stop\n' if success else b'abort\n')
            except OSError:
                success = False
            os.close(write_fd)
            _, status = os.waitpid(worker, 0)
            if status != 0:
                success = False
            write_register(0x118, 3)
            write_register(0x9c, 0x19 if success else 0x99)
            restored = registers()
            emit('restored', normal=success, enable=restored.get(0x118), pwm=restored.get(0x9c))
        except BaseException:
            success = False
            try:
                write_register(0x118, 3)
                write_register(0x9c, 0x99)
            finally:
                lock.close()
            raise
        if not success:
            lock.close()
    if not success:
        raise RuntimeError('Emergency high cooling remains enabled')
    try:
        time.sleep(10)
        temps, fans = sample()
        guard(temps, fans)
    except BaseException:
        write_register(0x118, 3)
        write_register(0x9c, 0x99)
        raise
    finally:
        lock.close()
    emit('final_status', rpm=fans, temperatures=temps)
    return 0

def interrupted(sig, frame):
    raise ControllerInterrupted('Interrupted by signal %d' % sig)

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    operation = parser.add_mutually_exclusive_group()
    operation.add_argument('--rpm', type=int, help='Target RPM for both fan assemblies (2200..6000)')
    operation.add_argument('--calibrate', action='store_true', help='60s guarded duty calibration')
    operation.add_argument('--preset', choices=sorted(PRESETS),
                           help='Temperature control: quiet, balanced, or cooling')
    operation.add_argument('--list-presets', action='store_true',
                           help='Print preset thresholds without accessing hardware')
    duration = parser.add_mutually_exclusive_group()
    duration.add_argument('--seconds', type=int, help='Finite lease, 30..3600 seconds; default 120')
    duration.add_argument('--continuous', action='store_true',
                          help='Run a temperature preset until stopped or a fault occurs')
    parser.add_argument('--boot-wait', type=int, default=0,
                        help='Read-only readiness wait, 0..600 seconds; requires --continuous')
    parser.add_argument('--log-file', help='Rotate JSON logs at 1 MiB, with two backups')
    args = parser.parse_args()
    if args.rpm is not None and not 2200 <= args.rpm <= 6000:
        parser.error('Target must be within 2200..6000 RPM; unattainable targets fail explicitly')
    if args.seconds is None:
        args.seconds = 120
    if not 30 <= args.seconds <= 3600:
        parser.error('Duration must be 30..3600 seconds')
    if args.continuous and args.preset is None:
        parser.error('--continuous requires --preset')
    if not 0 <= args.boot_wait <= 600 or (args.boot_wait and not args.continuous):
        parser.error('--boot-wait must be 0..600 and requires --continuous')
    if args.list_presets:
        emit('presets', presets=PRESETS, temperature_source='maximum of four sensors',
             hysteresis_celsius=THERMAL_HYSTERESIS, cooldown_seconds=THERMAL_COOLDOWN,
             emergency_temperature_celsius=TEMP_LIMIT)
        return 0
    for sig in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, interrupted)
    if args.log_file:
        configure_logging(args.log_file)
    if args.boot_wait:
        wait_ready(args.boot_wait)
    return run(args)

if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as error:
        emit('error', reason=str(error))
        sys.exit(1)
