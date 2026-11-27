"""
Startup position check — simulation only, no hardware, no serial port.

A pad whose limit switches read nothing at startup begins in ERROR. This
checks that it leaves ERROR by itself once the switches show a definite
position, and that the background re-check never overwrites a later error.

    DRONE_PAD_SIMULATION=true venv/bin/python tests/test_startup_resolve.py
"""
import os, sys, time

os.environ["DRONE_PAD_SIMULATION"] = "true"
os.environ["DRONE_PAD_SWITCH_ACTIVE_LOW"] = "true"   # matches the simulator's trigger = pull LOW
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from config import PadState, load_settings
from gpio_manager import GPIOManager
from motor_controller import MotorController
from pad_state_machine import PadStateMachine

FAILURES = []


def check(cond, msg):
    print(("  PASS  " if cond else "  FAIL  ") + msg)
    if not cond:
        FAILURES.append(msg)


def wait_for(pred, timeout_s):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(0.1)
    return pred()


def new_pad():
    settings = load_settings()
    assert settings.simulation_mode
    gpio = GPIOManager(settings); gpio.initialize()
    assert gpio.is_simulation, "refusing to run against real GPIO"
    pad = PadStateMachine(gpio, MotorController(gpio, settings), settings, docking=None, loop=None)
    return settings, gpio, pad


print("1. switches come up late -> ERROR clears by itself")
settings, gpio, pad = new_pad()
sw = settings.limit_switch_pins
st = pad.get_status()
check(st.state == PadState.ERROR and "Startup" in (st.error_message or ""), "starts in ERROR with no switch triggered")
gpio.sim_trigger_switch(sw.close_limit, True)
gpio.sim_trigger_switch(sw.lift_lower, True)
check(wait_for(lambda: pad.get_status().state == PadState.CLOSED, 8.0), "becomes CLOSED once close_limit + lift_lower read triggered")
check(pad.get_status().error_message is None, "error message cleared")
check(any(e.event == "STARTUP_RESOLVED" for e in pad.get_event_log()), "STARTUP_RESOLVED logged")
gpio.cleanup()

print("2. a later error is never overwritten")
settings, gpio, pad = new_pad()
sw = settings.limit_switch_pins
check(pad.get_status().state == PadState.ERROR, "starts in ERROR")
pad.emergency_stop()                                  # replaces the startup error
gpio.sim_trigger_switch(sw.close_limit, True)
gpio.sim_trigger_switch(sw.lift_lower, True)
time.sleep(6.0)
st = pad.get_status()
check(st.state == PadState.ERROR and st.error_message == "Emergency stop activated", "emergency-stop ERROR left alone")
check(pad.reset_from_error()["success"] and pad.get_status().state == PadState.CLOSED, "explicit reset still works")
gpio.cleanup()

print("\nFAILED: %d" % len(FAILURES) if FAILURES else "\nALL PASSED")
sys.exit(1 if FAILURES else 0)
