#!/usr/local/python/3.3.2/bin/python3
"""Experimental VDX6740 / NOS 6.0.2h fan controller. No startup installation.

The controller measures real tachometer RPM. Below normal speed it modulates
fan-enable bits at 20 Hz; above normal speed it alternates standard low/high
modes while keeping both fan assemblies enabled. This experimental modulation
method is not a vendor-supported continuous-PWM interface. Verified board only.
Default command is read-only status. All operating modes are finite leases.

Telemetry is sampled passively only while both enable bits are ON, rejecting
0xff counter samples. Standard NOS fan-status commands may still report a
transient Below-minimum warning during modulation. Their alarm settings are
not changed. This controller instead enforces live valid-tach and temperature
limits; this experimental distinction requires explicit operational approval.
"""
import argparse
import collections
import fcntl
import json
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

def emit(event, **values):
    values['event'] = event
    print(json.dumps(values, sort_keys=True), flush=True)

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
        raise RuntimeError('Unverified board or FPGA version; refusing writes')
    if regs.get(0x9c) != 0x19 or regs.get(0x118) != 3:
        raise RuntimeError('Start only from normal speed with both fans enabled')
    with open(DEBUG) as handle:
        if handle.read().strip() != 'Debug Level : 0':
            raise RuntimeError('Another diagnostic operation may be active')

def actuator(read_fd, duration, mode):
    """Independent actuator/watchdog. EOF/stale heartbeat => enabled + high."""
    pending = [1.0, 1.0]
    data = b''
    last_heartbeat = time.monotonic()
    expires = last_heartbeat + duration + 8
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
            if now > expires or now - last_heartbeat > HEARTBEAT_LIMIT:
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
                    duty = [float(x) for x in line.decode('ascii').split()]
                    lower = 0.0 if mode == 0x99 else 0.25
                    if (len(duty) != 2 or duty[0] != duty[1] or
                            not all(lower <= x <= 1.0 for x in duty)):
                        raise RuntimeError('Invalid duty command')
                    pending = duty
                    last_heartbeat = time.monotonic()
            if time.monotonic() >= deadline:
                return True

    try:
        write_register(0x9c, mode)
        running = True
        overruns = 0
        while running:
            start = time.monotonic()
            duties = list(pending)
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

def send(fd, duties):
    os.write(fd, ('%.5f %.5f\n' % tuple(duties)).encode('ascii'))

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
    if args.rpm is None and not args.calibrate:
        return 0
    validate_board(regs)
    guard(temps, fans)
    lock = open('/var/tmp/vdx6740-fanctl.lock', 'a')
    fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    seconds = 60 if args.calibrate else args.seconds
    mode = 0x99 if args.rpm is not None and args.rpm > 3000 else 0x19
    read_fd, write_fd = os.pipe()
    worker = os.fork()
    if worker == 0:
        os.close(write_fd)
        actuator(read_fd, seconds, mode)
    os.close(read_fd)
    success = False
    duty = 1.0 if args.calibrate else initial_duty(args.rpm, mode)
    duties = [duty, duty]
    filtered = [float(x) for x in fans]
    recent = collections.deque(maxlen=20)
    started = time.monotonic()
    last_log = -100
    last_control = -100
    try:
        send(write_fd, duties)
        while time.monotonic() - started < seconds:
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
            if args.calibrate:
                duty = (0.8, 0.6, 0.4, 0.3)[min(3, int(elapsed // 15))]
                duties = [duty, duty]
            elif elapsed > 5 and elapsed-last_control >= 5:
                measured = sum(fans) / 2.0
                filtered[0] = 0.5 * measured + 0.5 * filtered[0]
                error = args.rpm - filtered[0]
                if abs(error) > 40:
                    change = max(-0.025, min(0.025, error * 0.00005))
                    lower = 0.0 if mode == 0x99 else 0.25
                    duty = max(lower, min(1.0, duties[0] + change))
                    duties = [duty, duty]
                last_control = elapsed
            if args.rpm is not None and elapsed > 5:
                recent.append(list(fans))
            send(write_fd, duties)
            if elapsed - last_log >= 5:
                emit('sample', seconds=round(elapsed, 1), rpm=fans, temperatures=temps,
                     duty=[round(x, 4) for x in duties], target=args.rpm, profile=mode,
                     strategy='low_high' if mode == 0x99 else 'enable_pwm')
                last_log = elapsed
            time.sleep(max(0, 1 - (time.monotonic() - tick)))
        if args.rpm is not None:
            tolerance = max(120, int(args.rpm * 0.05))
            tracked = len(recent) == 20 and all(abs(v-args.rpm) <= tolerance for pair in recent for v in pair)
            emit('tracking_result', target=args.rpm, tolerance_rpm=tolerance,
                 within_tolerance_for_last_20_samples=tracked,
                 min_rpm=[min(x[i] for x in recent) for i in range(2)],
                 max_rpm=[max(x[i] for x in recent) for i in range(2)],
                 mean_rpm=[round(sum(x[i] for x in recent)/len(recent), 1) for i in range(2)])
            if not tracked:
                raise RuntimeError('Target was not held; no success is claimed')
        success = True
    finally:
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
        emit('restored', normal=success, enable=registers().get(0x118), pwm=registers().get(0x9c))
        lock.close()
    if not success:
        raise RuntimeError('Emergency high cooling remains enabled')
    time.sleep(10)
    temps, fans = sample()
    guard(temps, fans)
    emit('final_status', rpm=fans, temperatures=temps)
    return 0

def interrupted(sig, frame):
    raise RuntimeError('Interrupted by signal %d' % sig)

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    operation = parser.add_mutually_exclusive_group()
    operation.add_argument('--rpm', type=int, help='Target RPM for both fan assemblies (2200..6000)')
    operation.add_argument('--calibrate', action='store_true', help='60s guarded duty calibration')
    parser.add_argument('--seconds', type=int, default=120, help='Finite lease, 30..3600 seconds')
    args = parser.parse_args()
    if args.rpm is not None and not 2200 <= args.rpm <= 6000:
        parser.error('Target must be within 2200..6000 RPM; unattainable targets fail explicitly')
    if not 30 <= args.seconds <= 3600:
        parser.error('Duration must be 30..3600 seconds')
    for sig in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, interrupted)
    return run(args)

if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as error:
        emit('error', reason=str(error))
        sys.exit(1)
