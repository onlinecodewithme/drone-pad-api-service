# Slide and lift motor vibration — investigation and fix (2 December 2026)

## Summary

The slide motor (NEMA 23 on a TB6600) shook heavily and did not turn
smoothly. Changing the microstep DIP switches made no difference.

The cause was uneven STEP pulses from the Pi, not the motor, the driver or
the wiring. With an even pulse train the same motor, driver and DIP setting
turn smoothly.

The fix: the slide's STEP pulses now come from a small real-time helper
process (`step_pulser.py`) instead of a loop inside the service, and the
slide speed is set to the fastest speed verified smooth, 2500 pulses/s
(188 RPM).

The lift motor had the same roughness for the same reason and was moved to
the same helper later the same day (see [Lift motor](#lift-motor)).

**Status:** the slide is confirmed in the service with the mechanism
attached. The lift change has passed the simulation tests but has **not yet
been run on the lift**. See [Still to do](#still-to-do).

## Setup at the time

| Item | Value |
|---|---|
| Motor / driver | NEMA 23, TB6600, 24 V |
| DIP switches S1-S3 | ON, OFF, OFF = 1/4 microstep = 800 pulses per turn |
| Pins (BCM) | STEP 14, DIR 16 (inverted), ENA 12 (active low) |
| Motor load | none: uncoupled from the slide for all tests |
| Pi | Raspberry Pi 5, 4 cores, load average about 5 |
| Other load on the Pi | `gimbal_driver` ~95 % of a core, `run_ugv_control.py` ~73 %, `odrive_controller` ~50 % |

## What was found

### 1. The service's stepping loop stalls several times a second

The service made each pulse in a Python busy-wait loop
(`GPIOManager.step_pulse()`), in a thread of the multi-threaded service, at
normal priority, on a Pi with more runnable work than cores.

Measured by running that loop in simulation mode (no GPIO) and timestamping
every step, 10 s at the 1.5x "empty pad" speed (496 µs period):

| | Result |
|---|---|
| Typical step | 8 µs late |
| Steps more than one full period late | about 9 per second |
| Steps more than two periods late | about 3-4 per second |
| Worst stall | 5-7 ms (10+ missed step periods) |

Each stall tells a motor turning at 150 RPM to stop dead and then jump
straight back to speed. Microstepping cannot smooth that, which is why the
DIP switches made no difference.

### 2. `lgpio.tx_pulse()` is not the answer on this Pi

`tools/motor_spin_test.py` uses `lgpio.tx_pulse()`. Run on the slide at
500 µs/step it was still rough. On a Pi 5 that pulse train is made by a
normal-priority thread inside lgpio, so it is paused by the same load.

### 3. With even pulses the motor is smooth

`tools/slide_motor_diag.py` makes the pulses in its own single-threaded
process at `SCHED_FIFO` priority, pinned to core 3, sleeping most of each
period and busy-waiting the last 120 µs. It timestamps every pulse.

- Pin check: STEP, DIR and ENA pads all follow what the Pi drives (no damaged
  pad like GPIO 26 and 13 on the lift).
- 100, 200, 400, 800, 1333 and 2000 pulses/s, 4 s each: no pulse more than
  70 µs late. 2000 pulses/s (150 RPM) was reported smooth by hand.
- 2000 pulses/s for 137 s: 274,798 pulses, 11 late, worst 1.0 ms. Smooth.
- 2500 pulses/s (188 RPM) for 186 s: 464,734 pulses, 8 late, worst 0.9 ms.
  Smooth.

### 4. Above 188 RPM this method runs out

A continuous climb, 5 s per speed:

| Pulses/s | RPM | Pulse timing |
|---|---|---|
| 2000 | 150 | clean |
| 2500 | 188 | clean |
| 3000 | 225 | one 50 ms gap, 38 late pulses |
| 3500 - 10000 | 262 - 750 | 84 - 322 late pulses per 5 s, worst 2.3 - 2.8 ms |

From about 3000 pulses/s the half period is too short to sleep in, so the
process busy-waits all the time, and the kernel then takes the core away
from it at intervals. So 2500 pulses/s is the fastest speed this method can
be trusted at. It is a limit of the pulse generation, not a measured limit
of the motor. Where the motor itself stalled during the climb was not
recorded.

## What was changed

| File | Change |
|---|---|
| `step_pulser.py` (new) | `StepPulser` and its helper process. The helper owns the STEP line and makes the pulses the same way as the test script. The service tells it the speed through a small block of shared memory. |
| `gpio_manager.py` | Starts a pulser for each motor with `use_pulser`, and does not claim that motor's STEP pin itself. `disable_all_motors()` also halts the pulsers. If the helper cannot start, the motor falls back to the old in-process loop and an error is logged. |
| `motor_controller.py` | `run_until_limit()` hands a motor with a pulser to `_run_with_pulser()`: same cancel, pause/resume, timeout and limit-switch behaviour, but it only sets the speed and polls the limit switch every 1 ms. New `MotorPulserError` if the helper stops pulsing. Each move logs pulses sent and how many were late. |
| `config.py` | `MotorConfig.use_pulser` and `MotorConfig.min_step_delay_us`, `Settings.step_pulser_core`. Slide: 400 µs/step (was 750), pulser on, no speed-up below 400 µs. Lift: 550 µs/step as before, pulser on, speed-up capped at 400 µs. |
| `tools/slide_motor_diag.py` (new) | The diagnostic script, see below. |
| `tests/test_step_pulser.py` (new) | Simulation tests of the pulser-driven move with a fake helper. |

Behaviour that changed:

- **Slide speed** is 2500 pulses/s for every move. Before it was 1333
  pulses/s, or 2000 with the empty-pad speed-up. The empty-pad speed-up no
  longer changes the slide (it would go past the verified speed); on the
  lift it is capped at 2500 pulses/s.
- **Soft start**: a slide move starts at a third of its speed and reaches
  full speed in 0.5 s (before: over 400 steps).
- **Stopping at a limit switch** is unchanged in practice: the switch is
  still debounced for 50 ms, and the 1 ms poll adds little to that.

Safety of the helper:

- The service refreshes a keepalive stamp every millisecond during a move.
  If it is stale for 0.5 s (service hung or killed) the helper stops pulsing
  on its own.
- The helper exits when the service is gone, and `GPIOManager.cleanup()`
  ends it.
- Emergency stop disables the driver (ENA) as before and also halts the
  helper directly.

### Settings

| Variable | Default | Meaning |
|---|---|---|
| `DRONE_PAD_OPENING_STEP_DELAY_US` | `400` | Slide step period. 400 = 2500 pulses/s = 188 RPM at 1/4 microstep |
| `DRONE_PAD_OPENING_MIN_STEP_DELAY_US` | `400` | Shortest slide step period a speed-up may reach |
| `DRONE_PAD_OPENING_PULSER` | `true` | Slide pulses from the real-time helper. `false` = old in-process loop |
| `DRONE_PAD_LIFT_PULSER` | `true` | Same for the lift |
| `DRONE_PAD_LIFT_MIN_STEP_DELAY_US` | `400` | Shortest lift step period a speed-up may reach. 0 = no limit |
| `DRONE_PAD_STEP_PULSER_CORE` | `3` | CPU core the helper is pinned to |

To go back to the old behaviour: `DRONE_PAD_OPENING_PULSER=false` and
`DRONE_PAD_OPENING_STEP_DELAY_US=750` in `.env`, then restart the service.

The step delay is tied to the DIP switches. At 1/8 microstep the same 400 µs
gives 94 RPM; halving the delay to keep the speed would need 5000 pulses/s,
which this method cannot make cleanly.

## First run in the service

The first two opens through the updated service stopped after 2,076 and
3,834 pulses with:

```
MotorPulserError: Motor OPENING: step pulser stopped (keepalive lost)
```

The service had not gone quiet. The shared values were written with
`struct.pack_into()`, which zeroes the 8 bytes before writing them. The
helper reads the keepalive 2500 times a second from another process and now
and then read it as 0, took that for a dead service and stopped the motor.
A two-process test showed 8,121 such reads in 8 million; writing through a
`memoryview` cast (one 8-byte store) showed none.

Fixed in `step_pulser.py`: all shared values go through memoryview casts,
with a comment saying why. `tests/test_step_pulser.py` now also starts the
real helper without a pin and checks that it keeps pulsing while the
keepalive is refreshed and stops when it goes stale. A 60 s run of that
(143,732 pulses) did not drop.

After the fix, with the slide attached again, an open through the service
ran the full travel: 57,127 pulses in 25.8 s at 2500 pulses/s, 1 late pulse
(worst 556 µs).

## Lift motor

The lift (STEP GPIO 7, DIR 8, ENA 11) was rough in the same way: it used the
same in-process loop. It now uses its own helper process too
(`DRONE_PAD_LIFT_PULSER=true`, the default).

| | Before | Now |
|---|---|---|
| Normal speed | 550 µs delay + ~25 µs loop overhead, about 1740 pulses/s | 1818 pulses/s (550 µs period) |
| Empty-pad speed | 1.5x, about 2620 pulses/s | capped at 2500 pulses/s (400 µs), 1.375x |
| Full travel at empty-pad speed | 48,000 - 51,500 steps in 22 - 23.5 s | expected about 20 - 21 s |

The cap is `DRONE_PAD_LIFT_MIN_STEP_DELAY_US=400`: 2500 pulses/s is the
fastest the helper sends evenly. The lift was never run unloaded with the
diagnostic script (it sits in the mechanism between its limit switches, and
the script reads no switches), so its speeds were kept where they were
instead of being re-tuned.

To put only the lift back on the old loop: `DRONE_PAD_LIFT_PULSER=false` and
`DRONE_PAD_LIFT_MIN_STEP_DELAY_US=0` in `.env`.

## The diagnostic script

The motor must be free to turn: the script reads no limit switches.

```
sudo systemctl stop drone-pad
sudo venv/bin/python tools/slide_motor_diag.py                      # pin check + six speeds
sudo venv/bin/python tools/slide_motor_diag.py --speeds 2500 --seconds 600    # long run at one speed
sudo venv/bin/python tools/slide_motor_diag.py --climb --seconds 5 --speeds 2000,2500,3000
sudo venv/bin/python tools/slide_motor_diag.py --pulses 800         # exactly one turn at 1/4 microstep
sudo venv/bin/python tools/slide_motor_diag.py --pins-only          # no motion
sudo systemctl start drone-pad
```

Stop it with Ctrl+C or `sudo pkill -INT -f tools/slide_motor_diag.py`. Each
stage prints how even its pulses were. How to read the result:

| Motor behaviour | Meaning |
|---|---|
| Rough at every speed while the pulses are reported clean | Hardware: motor wiring, driver, or current setting |
| Smooth when slow, rough around one speed | Resonance |
| Smooth here, rough in the service | Pulse timing in the service |

## Still to do

1. **Run the lift through the service** (open, then close) and check it is
   smooth, reaches both limit switches, and logs
   `Motor LIFT: 2500 pulses/s, N pulses sent, M late` with few late pulses.
2. **Slide under load over time.** One full open at 188 RPM with the slide
   attached went through. If it ever stalls or loses steps, raise
   `DRONE_PAD_OPENING_STEP_DELAY_US` (500 = 150 RPM, 750 = 100 RPM).
3. **Higher speeds or finer microstepping** need pulses made in hardware.
   GPIO 14 can be a hardware PWM output (`PWM0_CHAN2`); that needs PWM
   enabled in `/boot/firmware/config.txt` and a reboot, and was not done.
4. **Not checked:** whether the driver reacts to the microstep switches at
   all (`--pulses 800` with a mark on the shaft shows it), and the driver's
   current setting (S4-S6).
