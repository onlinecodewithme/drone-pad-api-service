"""
Moves driven by the step pulser helper — simulation only, no hardware.

Two parts:

  1. What MotorController does with a pulser (a fake one): speed, soft
     start, limit switch, cancel, pause/resume, timeout, a helper that stops
     pulsing, and that a motor without a pulser still steps in-process.
  2. The real helper process, started without a pin (pin -1: timing only):
     it keeps pulsing as long as the keepalive is refreshed, stops when asked,
     and stops by itself when the keepalive goes stale.

    venv/bin/python tests/test_step_pulser.py
"""
import os, sys, threading, time

os.environ["DRONE_PAD_SIMULATION"] = "true"
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from config import Direction, MotorId, load_settings
from gpio_manager import GPIOManager
from motor_controller import (
    MotorCancelledError, MotorController, MotorPulserError, MotorTimeoutError,
)

FAILURES = []


def check(cond, msg):
    print(("  PASS  " if cond else "  FAIL  ") + msg)
    if not cond:
        FAILURES.append(msg)


class FakePulser:
    def __init__(self, pulses=True):
        self.pulses = pulses      # False: accepts run() but never pulses
        self.alive = True
        self.active = False
        self.steps = 0
        self.late = 0
        self.worst_late_us = 0.0
        self.keepalive_lost = False
        self.runs = []            # (pps, start_pps, ramp_s)
        self.keepalives = 0
        self.stops = 0

    def run(self, pps, start_pps, ramp_s):
        self.runs.append((pps, start_pps, ramp_s))
        self.active = self.pulses
        self.steps = 0

    def keepalive(self):
        self.keepalives += 1
        if self.active:
            self.steps += 3

    def stop(self, wait_s=0.2):
        self.stops += 1
        self.active = False

    def halt(self):
        self.active = False


settings = load_settings()
assert settings.simulation_mode
gpio = GPIOManager(settings)
gpio.initialize()
gpio.confirmed = lambda fn, **kw: False      # skip the 2 s "already there?" wait
motor = MotorController(gpio, settings)

slide = settings.opening_motor_config
lift = settings.lift_motor_config
check(slide.use_pulser and lift.use_pulser, "slide and lift both use the pulser")
check(lift.step_delay_us == 550 and lift.min_step_delay_us == 400, "lift runs at 550 us/step, sped up to 400 at most")
check(slide.step_delay_us == 400 and slide.min_step_delay_us == 400, "slide runs at 400 us/step, with no speed-up below it")
check(gpio.pulser(MotorId.OPENING) is None, "simulation starts no helper process")


def run(pulser, limit, cancel=None, pause=None, speed=1.0, motor_id=MotorId.OPENING):
    gpio._pulsers = {MotorId.OPENING: pulser} if pulser else {}
    pause = pause or threading.Event()
    if not pause.is_set() and pause is not PAUSED:
        pause.set()
    return motor.run_until_limit(motor_id, Direction.FORWARD, limit, cancel or threading.Event(), pause, speed_factor=speed)


PAUSED = threading.Event()

print("limit switch")
p = FakePulser()
t0 = time.monotonic()
ok = run(p, lambda: time.monotonic() - t0 > 0.15)
check(ok is True, "returns True at the limit")
check(len(p.runs) == 1 and abs(p.runs[0][0] - 2500) < 1, f"runs at 2500 pulses/s (got {p.runs[0][0]:.0f})")
check(abs(p.runs[0][1] - 2500 / 3) < 1, "soft-starts at a third of the speed")
check(not p.active and p.stops >= 1, "pulser stopped at the limit")
check(p.keepalives > 20, f"keepalive refreshed while moving ({p.keepalives}x)")

print("speed-up is capped at the verified speed")
p = FakePulser()
t0 = time.monotonic()
run(p, lambda: time.monotonic() - t0 > 0.05, speed=1.5)
check(abs(p.runs[0][0] - 2500) < 1, f"1.5x asked, still 2500 pulses/s (got {p.runs[0][0]:.0f})")

print("lift")
p = FakePulser()
t0 = time.monotonic()
gpio._pulsers = {MotorId.LIFT: p}
pause = threading.Event(); pause.set()
motor.run_until_limit(MotorId.LIFT, Direction.FORWARD, lambda: time.monotonic() - t0 > 0.05, threading.Event(), pause)
check(abs(p.runs[0][0] - 1e6 / 550) < 1, f"normal speed is 1818 pulses/s (got {p.runs[0][0]:.0f})")
p = FakePulser()
t0 = time.monotonic()
gpio._pulsers = {MotorId.LIFT: p}
motor.run_until_limit(MotorId.LIFT, Direction.FORWARD, lambda: time.monotonic() - t0 > 0.05, threading.Event(), pause, speed_factor=1.5)
check(abs(p.runs[0][0] - 2500) < 1, f"1.5x asked, capped at 2500 pulses/s (got {p.runs[0][0]:.0f})")

print("cancel")
p = FakePulser()
cancel = threading.Event()
threading.Timer(0.1, cancel.set).start()
try:
    run(p, lambda: False, cancel=cancel)
    check(False, "cancel raises MotorCancelledError")
except MotorCancelledError:
    check(True, "cancel raises MotorCancelledError")
check(not p.active, "pulser stopped on cancel")

print("pause / resume")
p = FakePulser()
pause = threading.Event()
pause.set()
t0 = time.monotonic()
threading.Timer(0.1, pause.clear).start()
threading.Timer(0.3, pause.set).start()
seen_stopped = []
threading.Timer(0.2, lambda: seen_stopped.append(not p.active)).start()
run(p, lambda: time.monotonic() - t0 > 0.5, pause=pause)
check(seen_stopped == [True], "pulser stopped while paused")
check(len(p.runs) == 2, f"resume starts the pulser again with a soft start ({len(p.runs)} runs)")

print("timeout")
p = FakePulser()
object.__setattr__(slide, "timeout_seconds", 0.2)
try:
    run(p, lambda: False)
    check(False, "timeout raises MotorTimeoutError")
except MotorTimeoutError:
    check(True, "timeout raises MotorTimeoutError")
check(not p.active, "pulser stopped on timeout")
object.__setattr__(slide, "timeout_seconds", 60.0)

print("helper that stops pulsing")
p = FakePulser(pulses=False)
try:
    run(p, lambda: False)
    check(False, "a silent helper raises MotorPulserError")
except MotorPulserError:
    check(True, "a silent helper raises MotorPulserError")
p = FakePulser()
threading.Timer(0.1, lambda: setattr(p, "alive", False)).start()
try:
    run(p, lambda: False)
    check(False, "a dead helper raises MotorPulserError")
except MotorPulserError:
    check(True, "a dead helper raises MotorPulserError")

print("motor without a pulser")
pulses = []
real = gpio.step_pulse
gpio.step_pulse = lambda motor_id, step_delay_us=None: pulses.append(step_delay_us)
run(None, lambda: len(pulses) >= 50, motor_id=MotorId.LIFT)
gpio.step_pulse = real
check(len(pulses) == 50, "without a helper the lift steps in-process (the fallback)")

print("emergency stop halts the pulser")
p = FakePulser()
p.active = True
gpio._pulsers = {MotorId.OPENING: p}
motor.emergency_stop()
check(not p.active, "disable_all_motors() halts the pulser")
gpio._pulsers = {}

gpio.cleanup()

print("real helper process, no pin")
from step_pulser import StepPulser, KEEPALIVE_S
hp = StepPulser(-1, settings.step_pulser_core, "test")
check(hp.start(), "helper starts")
hp.run(2500, 2500 / 3, 0.5)
t0 = time.monotonic()
dropped = False
while time.monotonic() - t0 < 8.0:      # as the service does: keepalive every ms
    hp.keepalive()
    time.sleep(0.001)
    if time.monotonic() - t0 > 0.3 and not hp.active:
        dropped = True
        break
check(not dropped, "keeps pulsing for 8 s while the keepalive is refreshed")
check(not hp.keepalive_lost, "no false keepalive loss")
hp.stop()
sent = hp.steps
check(not hp.active, "stops when asked")
check(18000 < sent < 20500, f"sent about 2500 pulses/s after the soft start ({sent} in 8 s)")
print(f"        late pulses: {hp.late}, worst {hp.worst_late_us:.0f} us, real-time: {hp.realtime}")

hp.run(1000, 1000, 0.1)
time.sleep(0.2)
check(hp.active, "second move starts")
t0 = time.monotonic()
while hp.active and time.monotonic() - t0 < 3.0:   # no keepalive from here on
    time.sleep(0.01)
took = time.monotonic() - t0
check(not hp.active and hp.keepalive_lost, "stops by itself when the keepalive goes stale")
check(took < KEEPALIVE_S + 0.3, f"within {KEEPALIVE_S} s of the last keepalive (took {took:.2f} s after 0.2 s)")
hp.halt()
time.sleep(0.05)
check(not hp.active, "does not start again while the stale target is cleared")
hp.close()
check(not hp.alive, "helper process ends on close()")

print()
if FAILURES:
    print(f"{len(FAILURES)} FAILED:")
    for f in FAILURES:
        print("  -", f)
    sys.exit(1)
print("ALL PASSED")
