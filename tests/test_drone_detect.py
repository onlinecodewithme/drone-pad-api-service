"""
Drone-on-pad check during close — simulation only. No hardware and no real
serial port.

A fake ESP32 answers on a pseudo-terminal with a chosen ultrasonic reading
(Drone_dist=...). Then a simulated, lifted pad is closed in propeller_only
mode. PROPCYCLE must run only when a drone is seen, or when the sensor can't
tell.

    venv/bin/python tests/test_drone_detect.py
"""
import asyncio, os, pty, sys, threading, time, tty
from dataclasses import replace

os.environ["DRONE_PAD_SIMULATION"] = "true"
os.environ["DRONE_PAD_SWITCH_ACTIVE_LOW"] = "true"
os.environ["DRONE_PAD_DOCK_MODE"] = "propeller_only"
os.environ["DRONE_PAD_DOCK_MODE_FILE"] = "/nonexistent/dock_mode"
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from config import DockMode, PadState, load_settings
from gpio_manager import GPIOManager
from motor_controller import MotorController
from pad_state_machine import PadStateMachine
from docking_controller import DockingController, drone_presence

FAILURES = []


def check(cond, msg):
    print(("  PASS  " if cond else "  FAIL  ") + msg)
    if not cond:
        FAILURES.append(msg)


class FakeEsp32:
    def __init__(self):
        self.master, slave = pty.openpty()
        tty.setraw(slave)
        self.port = os.ttyname(slave)
        self._slave = slave
        self.drone_dist = "FAR"   # None = old firmware without the sensor
        self.received = []
        threading.Thread(target=self._run, daemon=True).start()

    def send(self, line):
        os.write(self.master, (line + "\r\n").encode())

    def _run(self):
        buf = b""
        while True:
            buf += os.read(self.master, 1024)
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                cmd = line.decode().strip().upper()
                self.received.append(cmd)
                if cmd == "STATUS":
                    dist = f" Drone_dist={self.drone_dist}" if self.drone_dist is not None else ""
                    self.send(f"[STATUS] State=UNDOCKED Prop_open=open Prop_close=HIT{dist} LED=OFF")
                elif cmd == "PROPCYCLE":
                    threading.Thread(target=self._prop_cycle, daemon=True).start()

    def _prop_cycle(self):
        for line in ("STATE:PROP_CYCLE_OPEN", "STATE:PROP_CYCLE_CLOSE",
                     "PROP_CYCLE_COMPLETE -- propeller closed", "STATE:UNDOCKED"):
            time.sleep(0.1)
            self.send(line)


print("drone_presence():")
check(drone_presence("12.5", 30) == (True, drone_presence("12.5", 30)[1]), "12.5 cm -> drone")
check(drone_presence("30.0", 30)[0] is True, "exactly at the threshold -> drone")
check(drone_presence("80.2", 30)[0] is False, "80 cm -> no drone")
check(drone_presence("FAR", 30)[0] is False, "FAR -> no drone")
check(drone_presence("ERR", 30)[0] is None, "ERR -> can't tell")
check(drone_presence(None, 30)[0] is None, "old firmware -> can't tell")
check(drone_presence("garbage", 30)[0] is None, "unparseable -> can't tell")

loop = asyncio.new_event_loop()
threading.Thread(target=loop.run_forever, daemon=True).start()

settings = load_settings()
assert settings.simulation_mode and settings.dock_mode == DockMode.PROPELLER_ONLY
esp = FakeEsp32()
dock = DockingController(replace(settings.docking_config, port=esp.port, connect_timeout_seconds=3.0))
asyncio.run_coroutine_threadsafe(dock.connect(), loop).result(10)

gpio = GPIOManager(settings); gpio.initialize()
assert gpio.is_simulation
sw = settings.limit_switch_pins
motor = MotorController(gpio, settings)
pad = PadStateMachine(gpio, motor, settings, docking=dock, loop=loop)

speeds = []   # (motor, speed_factor) of every move the pad makes
_real_run = motor.run_until_limit
def _recording_run(**kw):
    speeds.append((kw["motor_id"].value, kw.get("speed_factor", 1.0)))
    return _real_run(**kw)
motor.run_until_limit = _recording_run


def put_pad_open_and_lifted():
    gpio.sim_trigger_switch(sw.close_limit, False)
    gpio.sim_trigger_switch(sw.lift_lower, False)
    gpio.sim_trigger_switch(sw.open_limit, True)
    gpio.sim_trigger_switch(sw.lift_upper, True)


def put_pad_closed():
    gpio.sim_trigger_switch(sw.open_limit, False)
    gpio.sim_trigger_switch(sw.lift_upper, False)
    gpio.sim_trigger_switch(sw.close_limit, True)
    gpio.sim_trigger_switch(sw.lift_lower, True)


def open_and_watch(timeout=30.0):
    seen = []
    r = pad.open()
    assert r["success"], r
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        st = pad.get_status().state
        if not seen or seen[-1] != st:
            seen.append(st)
        if st == PadState.OPENING_SLIDE:
            gpio.sim_trigger_switch(sw.close_limit, False)
            gpio.sim_trigger_switch(sw.open_limit, True)
        elif st == PadState.OPENING_LIFT:
            gpio.sim_trigger_switch(sw.lift_lower, False)
            gpio.sim_trigger_switch(sw.lift_upper, True)
        elif st in (PadState.OPEN, PadState.ERROR) and len(seen) > 1:
            break
        time.sleep(0.02)
    return seen


def close_and_watch(timeout=30.0):
    """Close, playing the limit switches as the simulated motors move. Returns the states seen."""
    seen = []
    r = pad.close()
    assert r["success"], r
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        st = pad.get_status().state
        if not seen or seen[-1] != st:
            seen.append(st)
        if st == PadState.CLOSING_LIFT:
            gpio.sim_trigger_switch(sw.lift_upper, False)
            gpio.sim_trigger_switch(sw.lift_lower, True)
        elif st == PadState.CLOSING_SLIDE:
            gpio.sim_trigger_switch(sw.open_limit, False)
            gpio.sim_trigger_switch(sw.close_limit, True)
        elif st in (PadState.CLOSED, PadState.ERROR) and len(seen) > 1:
            break
        time.sleep(0.02)
    return seen


for label, dist, expect_prop in (
    ("drone on the pad (12.0 cm)", "12.0", True),
    ("empty pad (FAR)", "FAR", False),
    ("empty pad (150 cm)", "150.0", False),
    ("sensor fault (ERR)", "ERR", True),
    ("old firmware (no reading)", None, True),
):
    # Fast only when the pad is confidently empty — same cases that skip PROPCYCLE.
    want = 1.0 if expect_prop else 1.5

    print(f"Open with {label}:")
    esp.drone_dist = dist
    put_pad_closed()
    speeds.clear()
    seen = open_and_watch()
    check(seen[-1] == PadState.OPEN, f"pad ends OPEN (states: {[s.value for s in seen]})")
    check(speeds == [("OPENING", want), ("LIFT", want)], f"slide + lift at {want}x (got {speeds})")

    print(f"Close with {label}:")
    put_pad_open_and_lifted()
    esp.received.clear()
    speeds.clear()
    seen = close_and_watch()
    ran = "PROPCYCLE" in esp.received
    check(seen[-1] == PadState.CLOSED, f"pad ends CLOSED (states: {[s.value for s in seen]})")
    check(ran == expect_prop, f"PROPCYCLE {'sent' if expect_prop else 'skipped'}")
    check((PadState.DOCKING in seen) == expect_prop,
          "DOCKING state " + ("entered" if expect_prop else "never entered — straight to lift down"))
    check(speeds == [("LIFT", want), ("OPENING", want)], f"lift + slide at {want}x (got {speeds})")

print("Close with an empty pad but detection disabled:")
settings.drone_detect_enabled = False
esp.drone_dist = "FAR"
put_pad_open_and_lifted()
esp.received.clear()
seen = close_and_watch()
check(seen[-1] == PadState.CLOSED and "PROPCYCLE" in esp.received, "PROPCYCLE always runs")
check(all(f == 1.0 for _, f in speeds), f"and normal speed (got {speeds})")
settings.drone_detect_enabled = True

print("Speed-up turned off (factor 1.0) with an empty pad:")
settings.empty_pad_speed_factor = 1.0
put_pad_open_and_lifted()
speeds.clear()
seen = close_and_watch()
check(seen[-1] == PadState.CLOSED and all(f == 1.0 for _, f in speeds), f"normal speed (got {speeds})")
settings.empty_pad_speed_factor = 1.5

print("Link down while opening:")
asyncio.run_coroutine_threadsafe(dock.disconnect(), loop).result(5)
put_pad_closed()
speeds.clear()
t0 = time.monotonic()
seen = open_and_watch()
check(seen[-1] == PadState.OPEN and all(f == 1.0 for _, f in speeds), f"opens at normal speed (got {speeds})")
check(time.monotonic() - t0 < 10, "without waiting for the link to come back")

print("Fast-move step timing (soft start, then ramp from the configured delay):")
# This is the in-process loop, the fallback when a motor has no step pulser
# (always the case in simulation). Lift the lift's speed-up cap so 2x is 2x.
_lift_cap = settings.lift_motor_config.min_step_delay_us
object.__setattr__(settings.lift_motor_config, "min_step_delay_us", 0)
delays = []
_real_pulse = gpio.step_pulse
gpio.step_pulse = lambda motor_id, step_delay_us=None: delays.append(step_delay_us)
from config import Direction, MotorId
from motor_controller import _FAST_CAL_STEPS, _FAST_RAMP_STEPS, _START_RAMP_STEPS, _START_SLOWDOWN
count = {"n": 0}
def stop_after(n):
    def check_fn():
        count["n"] += 1
        return count["n"] > n
    return check_fn
gpio.sim_trigger_switch(sw.lift_upper, False)
_real_run(motor_id=MotorId.LIFT, direction=Direction.FORWARD, limit_check=stop_after(_START_RAMP_STEPS + _FAST_CAL_STEPS + _FAST_RAMP_STEPS + 300 + 3),
          cancel_event=threading.Event(), pause_event=pad._pause_event, speed_factor=2.0)
base = settings.lift_motor_config.step_delay_us
cal = _START_RAMP_STEPS
top = cal + _FAST_CAL_STEPS + _FAST_RAMP_STEPS
check(delays[0] == int(base * _START_SLOWDOWN), f"starts {_START_SLOWDOWN:g}x slower (got {delays[0]} µs)")
check(all(d in (None, base) for d in delays[cal:cal + _FAST_CAL_STEPS + 1]),
      f"calibration steps at the configured {base} µs")
delays = [base if d is None else d for d in delays]
# The stubbed pulse has ~no overhead, so the calibrated fast delay is ~base/2.
check(abs(delays[top] - base / 2) <= 5 and delays[-1] == delays[top],
      f"~{base // 2} µs from step {top} on (got {delays[top]}, {delays[-1]})")
check(all(a >= b for a, b in zip(delays, delays[1:])), "delay only ever decreases")

print("Normal-speed move soft-starts, and again after a pause:")
delays.clear()
count["n"] = 0
pause = threading.Event(); pause.set()
def pausing_check():
    count["n"] += 1
    if count["n"] == _START_RAMP_STEPS + 100:
        pause.clear()
        threading.Timer(0.05, pause.set).start()
    return count["n"] > 2 * _START_RAMP_STEPS + 200
_real_run(motor_id=MotorId.LIFT, direction=Direction.FORWARD, limit_check=pausing_check,
          cancel_event=threading.Event(), pause_event=pause)
slow = int(base * _START_SLOWDOWN)
check(delays[0] == slow and delays[_START_RAMP_STEPS] is None,
      f"{slow} µs at step 0, configured delay from step {_START_RAMP_STEPS}")
check(all(a >= b for a, b in zip(delays[:_START_RAMP_STEPS], delays[1:_START_RAMP_STEPS])), "speeding up in between")
resumed = delays.index(slow, _START_RAMP_STEPS) if slow in delays[_START_RAMP_STEPS:] else -1
check(resumed > 0 and delays[resumed - 1] is None and delays[resumed + _START_RAMP_STEPS] is None,
      "slow again right after the pause, then back to the configured delay")
gpio.step_pulse = _real_pulse
object.__setattr__(settings.lift_motor_config, "min_step_delay_us", _lift_cap)

gpio.cleanup()
print("\nFAILED: %d" % len(FAILURES) if FAILURES else "\nALL PASSED")
sys.exit(1 if FAILURES else 0)
