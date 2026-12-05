# VDX6740 Experimental Fan Controller

[![Gitleaks](https://github.com/yattuLizard/vdx6740-fanctl/actions/workflows/gitleaks.yml/badge.svg?branch=main)](https://github.com/yattuLizard/vdx6740-fanctl/actions/workflows/gitleaks.yml)

[日本語](README.md) | English

> [!WARNING]
> This is an experimental, unofficial fan controller for the Brocade VDX 6740. Direct hardware register manipulation may interfere with the built-in thermal management and cause overheating, hardware damage, or network outages.
>
> Tested on only one device. Not recommended for production or unattended operation.

An experimental fan controller for the Brocade VDX 6740, built from analysis of a real unit. It supports a fixed target RPM and three presets that change the target RPM with temperature. At or below normal-mode speed it duty-cycles the fan enable bits; above normal-mode speed it switches between the normal and high-speed modes.

The fixed-RPM version was confirmed to run on the switch's own Python 3.3.2. The temperature-driven version was tested for 120 seconds with the quiet preset and then put into continuous operation. The highest temperature during that check was 50°C, and the program chose a target of 3,000 RPM. Switching control methods across temperature boundaries and the thermal behavior of every preset have not been verified on hardware.

**This is not a vendor-supported control method. At low speeds the standard CLI may briefly report `Below minimum`. Long-term operation, fan lifetime, and cooling capacity under load have not been verified.**

## Documentation

The documents below are in Japanese.

- [Technical write-up: from register analysis to synchronized measurement and RPM control](docs/analysis.ja.md)
- [Temperature-driven control and the three presets](docs/thermal-control.ja.md)
- [Continuous operation and autostart on NOS](docs/service.ja.md)
- [Summary data from hardware tests](results/hardware-summary.json)
- [Software validation record for the temperature-driven version](results/software-validation.json)
- [Deployment record for the quiet preset](results/quiet-deployment.json)
- [MIT License](LICENSE)

## Tested environment

| Item | Value |
| --- | --- |
| Device | Brocade VDX 6740, one test unit |
| NOS | 6.0.2h |
| Board ID / HW revision | `0x83` / `7` |
| FPGA version | `0x002333a3` |
| Runtime | Linux inside the switch, Python 3.3.2, root |
| Fans | 2 groups, 3 rotors per group |

Before it starts controlling the fans, the program checks the Board ID, HW revision and FPGA version. A match does not guarantee that it works on another unit. The read-only status check runs before this verification.

## Usage

Log in to a **root shell on the VDX** with administrative access, for example through the serial console, and copy the files there. The examples below assume the files are in `/var/tmp/vdx6740-fanctl` on the switch. Run the program on the VDX itself, not on a Linux jump host or a development PC.

The status check is read-only.

```sh
/usr/local/python/3.3.2/bin/python3 /var/tmp/vdx6740-fanctl/vdx6740_fanctl.py
```

Control both fan groups at a target of 2,400 RPM for 120 seconds:

```sh
/usr/local/python/3.3.2/bin/python3 /var/tmp/vdx6740-fanctl/vdx6740_fanctl.py --rpm 2400 --seconds 120
```

| Option | Behavior |
| --- | --- |
| no arguments | Read-only status display |
| `--rpm N` | Integer target shared by both groups, 2,200 to 6,000 RPM |
| `--preset NAME` | Temperature-driven control. One of `quiet`, `balanced` or `cooling` |
| `--list-presets` | Show the preset temperature tables. Does not access the hardware |
| `--seconds S` | 30 to 3,600 seconds. Defaults to 120 |
| `--continuous` | Run a preset until stopped or until an error. Cannot be combined with `--seconds` |
| `--boot-wait S` | Wait 0 to 600 seconds for the system to be ready. Only with `--continuous`; waits using reads only |
| `--log-file PATH` | Save JSON logs, rotated at 1 MiB with two backups. The child process writes its own file |
| `--calibrate` | Hardware calibration run: 80, 60, 40 and 30% enable ratios for 15 seconds each, 60 seconds in total |

Not every RPM in the allowed range has been tested. Fan speed depends on the unit and its environment, and short runs may not converge.

With a fixed RPM, holding the target is judged from 20 once-per-second measurements taken just before the end. It passes when, for both groups, every measurement is within `max(120, floor(target RPM × 0.05))` RPM of the target. A group's RPM is computed by taking the median of three frames for each rotor and then the minimum of the three rotors in the group.

Results are written to standard output as JSON Lines. The exit code is `0` on success and non-zero on failure. Besides the averages in `tracking_result`, also check `within_tolerance_for_last_20_samples` and `restored`.

At the start of control, the state is both groups enabled, normal mode and debug level 0. If the high-speed state remains after an error, an administrator needs to find the cause and restore the normal state.

## Temperature-driven control

The target RPM is chosen from the highest of the four temperature sensors. When the temperature rises, the target goes up within the same measurement cycle. When it falls, the target drops by one step after the temperature has stayed at least 2°C below the start of the current step for 30 seconds. The actual fan speed takes time to reach a new target.

| Preset | Target RPM as temperature rises |
| --- | --- |
| `quiet` | below 48°C: 2,400 → 48°C: 2,600 → 50°C: 3,000 → 52°C: 4,000 → 53°C: 5,000 → 54°C: 6,000 |
| `balanced` | below 45°C: 2,600 → 45°C: 3,000 → 48°C: 4,000 → 50°C: 5,000 → 52°C: 6,000 |
| `cooling` | below 42°C: 3,000 → 42°C: 4,000 → 46°C: 5,000 → 49°C: 6,000 |

![Target RPM of the three presets as temperature rises](docs/images/temperature-presets.svg)

The chart shows the configured values for rising temperatures over 35 to 55°C. It is not measured thermal behavior, and it does not include the hysteresis or waiting time used when the temperature falls.

These tables were not derived from thermal testing on hardware; they are a starting point for tuning. With every preset, the program stops controlling the fans at 55°C or above and switches them back to high speed. It does not resume automatically when the temperature drops.

Use the balanced preset for 10 minutes:

```sh
/usr/local/python/3.3.2/bin/python3 /var/tmp/vdx6740-fanctl/vdx6740_fanctl.py --preset balanced --seconds 600
```

To run the quiet preset continuously, pass `--preset quiet --continuous` to the installed script. On the test unit, a dedicated init script was installed and set to start on normal boot. Stopping it manually returns the fans to high-speed cooling. See the [service guide](docs/service.ja.md) (Japanese) for how to operate it and how far reboots were tested.

In temperature-driven mode, once 65 seconds have passed since the last target change, the program checks every cycle that the last 20 measurements are within tolerance. If they are not, it returns the fans to high speed and exits with an error. This measurement history is cleared whenever the target changes. If the time limit is reached before the speed settles, the program can exit normally with `thermal_result.state` set to `settling`, so an exit code of `0` alone does not mean the target was held. See the [temperature-driven control guide](docs/thermal-control.ja.md) (Japanese) for details.

## Safety checks and limitations

- The program aborts if any of the four temperature sensors reads 55°C or above, or if a valid rotor measurement is below 1,800 RPM.
- It aborts unless it gets three frames within 250 ms in which both groups are enabled and all six counters are in `1..254`. Reading the temperatures has a separate 4-second timeout.
- It also aborts on sensor errors, on changes in the monitored fan, power supply or airflow values, and on repeated cycle overruns.
- An independent child process detects when the monitoring process exits, when communication stops for 6 seconds, and when the time limit is exceeded. On an error it enables both groups and tries to switch them back to high speed.
- When a timed run ends normally, both groups are enabled and return to normal mode. When continuous operation is stopped by a signal, or on an error, the program switches the fans back to high-speed cooling.
- If the switch itself requests high speed during low-speed control, the program stops controlling the fans. In control that switches between normal and high-speed modes, the program cannot tell its own writes apart from the same mode value written by something else.
- Recovery is not guaranteed if both processes stop at the same time, if the OS stops, or if the registers cannot be written. The program does not change alarm settings, but full coordination with the standard environmental monitoring is not guaranteed either.

These thresholds and recovery steps were chosen for this experiment. They are not the manufacturer's safety specifications.

## Measured results

The following is the hardware test record of the [saved fixed-RPM version](results/fixed-rpm-tested.py). It does not show results for the temperature-driven feature or for the latest version.

Tested on 2026-11-05, running each target for 120 seconds. The values are averages of the last 20 measurements.

| Target RPM | Fan group 1 | Fan group 2 |
| ---: | ---: | ---: |
| 2,400 | 2,391.3 | 2,360.6 |
| 2,600 | 2,598.0 | 2,573.1 |
| 4,000 | 4,012.4 | 3,968.1 |

![Average RPM per fan group in the fixed-RPM hardware test](docs/images/fixed-rpm-results.svg)

Source: [hardware test summary](results/hardware-summary.json). These are results of the fixed-RPM version on one test unit, not measurements of the temperature-driven version.

The highest temperature during control was 51°C. After sending `SIGSTOP` to the monitoring process, the high-speed register state was observed 6.059 seconds later; after `SIGKILL`, 0.027 seconds later. In both cases the fans were at about 6,000 RPM two seconds after that. These are the values measured in this test, not guaranteed recovery times.

PSU2 already showed a fault before the test started. These results do not substitute for testing with healthy redundant power supplies or under high load.

After the 2,400 and 2,600 RPM tests, the control method above normal-mode speed and the way holding accuracy is judged and recorded were changed. The low-speed control was not changed. The [technical write-up](docs/analysis.ja.md) (Japanese) records the test order, failed attempts, and why the pass criteria were changed.

## Tests on a development PC

43 tests have been checked with Python 3.10: the 11 existing tests for reading and safety checks, plus 32 added tests covering temperature boundaries, waiting before stepping down, switching control methods, monitoring errors, fixed-RPM behavior, continuous operation and the boot wait. Hardware registers, sensors, inter-process communication and other external operations are mocked.

```sh
python -m unittest discover -s tests -p "test_*.py"
```

The controller has also been checked to parse as Python 3.3 syntax. Simulated tests on a PC do not replace testing with Python 3.3.2 on the switch or with real fans.

## What is published

This repository contains the control script, an independently written analysis, tests and summarized measurements. It does not include the manufacturer's firmware, shared libraries, full disassembly, login credentials, IP addresses or the unit's serial number.

The MIT License applies to the original work created in this repository. It does not transfer any rights to product names or trademarks, and it does not imply approval by the manufacturer.
