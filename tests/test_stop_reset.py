"""
Emergency stop and reset at any time — simulation only, no hardware, no serial port.

Stops the pad in every kind of state (idle, moving, paused, waiting for the
dock link, dock command in flight, already stopped) and resets it from each,
including from between the limit switches.

    DRONE_PAD_SIMULATION=true venv/bin/python tests/test_stop_reset.py
"""
import asyncio, os, sys, threading, time

os.environ["DRONE_PAD_SIMULATION"] = "true"
os.environ["DRONE_PAD_SWITCH_ACTIVE_LOW"] = "true"   # matches the simulator's trigger = pull LOW
os.environ["DRONE_PAD_DRONE_DETECT_ENABLED"] = "false"
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from config import DockMode, DockStatus, PadState, load_settings
from gpio_manager import GPIOManager
from motor_controller import MotorController
from pad_state_machine import PadStateMachine

FAILURES = []


def check(cond, msg):
    print(("  PASS  " if cond else "  FAIL  ") + msg)
    if not cond:
        FAILURES.append(msg)


def wait_for(cond, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if cond():
            return True
        time.sleep(0.05)
    return cond()


class FakeDock:
    """Stands in for DockingController: a link that can be down, and a command that never finishes."""
    def __init__(self):
        self.is_connected = False
        self.is_busy = False
        self.sent = []

    async def propeller_cycle(self):
        self.sent.append("PROPCYCLE")
        await asyncio.sleep(3600)
        return DockStatus.UNKNOWN

    async def reset(self):
        self.sent.append("RESET")


loop = asyncio.new_event_loop()
threading.Thread(target=loop.run_forever, daemon=True).start()

settings = load_settings()
assert settings.simulation_mode
settings.dock_mode = DockMode.PROPELLER_ONLY
gpio = GPIOManager(settings); gpio.initialize()
assert gpio.is_simulation, "refusing to run against real GPIO"
sw = settings.limit_switch_pins


def switches(open_limit=False, lift_upper=False, close_limit=False, lift_lower=False):
    gpio.sim_trigger_switch(sw.open_limit, open_limit)
    gpio.sim_trigger_switch(sw.lift_upper, lift_upper)
    gpio.sim_trigger_switch(sw.close_limit, close_limit)
    gpio.sim_trigger_switch(sw.lift_lower, lift_lower)


def closed(): switches(close_limit=True, lift_lower=True)
def opened(): switches(open_limit=True, lift_upper=True)
def between(): switches(lift_lower=True)       # slide has left the close limit, lift still down


def timed_stop():
    t = time.monotonic()
    result = pad.emergency_stop()
    return result, time.monotonic() - t


def thread_gone():
    return not (pad._sequence_thread and pad._sequence_thread.is_alive())


closed()
dock = FakeDock()
motor = MotorController(gpio, settings)
pad = PadStateMachine(gpio, motor, settings, docking=dock, loop=loop)
state = lambda: pad.get_status().state

print("\n=== 1. Idle: stop, reset, and reset again ===")
check(state() == PadState.CLOSED, f"starts CLOSED (got {state().value})")
r = pad.reset_from_error()
check(r["success"] and state() == PadState.CLOSED, f"reset while idle is accepted: {r['message']}")
r, took = timed_stop()
check(r["success"] and state() == PadState.ERROR, "stop while idle -> ERROR")
r, took = timed_stop()
check(r["success"] and state() == PadState.ERROR, "stop while already stopped is accepted")
r = pad.reset_from_error()
check(r["success"] and state() == PadState.CLOSED, f"reset -> CLOSED: {r['message']}")

print("\n=== 2. Stopped while moving, between the limits ===")
check(pad.open()["success"], "open accepted")
check(wait_for(lambda: state() == PadState.OPENING_SLIDE, 3.0), "slide is opening")
between()
r = pad.reset_from_error()
check(r["success"] and state() == PadState.OPENING_SLIDE, f"reset while moving changes nothing: {r['message']}")
r, took = timed_stop()
check(state() == PadState.ERROR and thread_gone(), f"stopped, sequence thread gone ({took:.2f}s)")
t = time.monotonic()
r = pad.reset_from_error()
took = time.monotonic() - t
st = pad.get_status()
check(r["success"] and st.state == PadState.STOPPED and st.error_message is None,
      f"reset between limits -> STOPPED in {took:.1f}s: {r['message']}")
check(took < 3.0, "reset between limits takes under 3 s")
check(pad.toggle()["success"] is False, "toggle: nothing to pause while STOPPED")
r = pad.reset_from_error()
check(r["success"] and state() == PadState.STOPPED, "reset again while STOPPED is accepted")

print("\n=== 3. Close continues from STOPPED; stop while paused; stop and reset back to back ===")
check(pad.close()["success"], "close accepted from STOPPED")
check(wait_for(lambda: state() == PadState.CLOSING_SLIDE, 5.0), f"slide is closing (got {state().value})")
check(pad.toggle()["success"] and pad.get_status().is_paused, "paused")
r, took = timed_stop()
check(state() == PadState.ERROR and thread_gone() and not pad.get_status().is_paused,
      f"stopped while paused ({took:.2f}s)")
check(pad.open()["success"], "open accepted straight from ERROR (no reset needed)")
check(wait_for(lambda: state() == PadState.OPENING_SLIDE, 3.0), "slide is opening")
results = {}
stopper = threading.Thread(target=lambda: results.update(stop=pad.emergency_stop()))
stopper.start(); time.sleep(0.02)
results["reset"] = pad.reset_from_error()      # sent while the stop may still be finishing
stopper.join()
if not results["reset"]["success"] or state() == PadState.ERROR:
    results["reset"] = pad.reset_from_error()
check(state() == PadState.STOPPED and thread_gone(), f"stop then immediate reset -> STOPPED (got {state().value})")
closed()
check(pad.close()["success"] and wait_for(lambda: state() == PadState.CLOSED, 8.0), "close finishes -> CLOSED")

print("\n=== 4. Stopped while the close is waiting for the dock link ===")
opened()
check(pad.reset_from_error()["success"] and state() == PadState.OPEN, "reset re-reads the switches -> OPEN")
dock.is_connected = False
check(pad.close()["success"], "close accepted")
check(wait_for(lambda: state() == PadState.DOCKING, 4.0), f"waiting on the dock step (got {state().value})")
r, took = timed_stop()
check(took < 3.0 and thread_gone(), f"stop returns promptly and the sequence is gone ({took:.2f}s)")
dock.is_connected = True; time.sleep(1.5)       # link comes back after the stop
check("PROPCYCLE" not in dock.sent, f"no dock command sent after the stop (sent: {dock.sent})")
check(state() == PadState.ERROR, f"still ERROR (got {state().value})")
r = pad.reset_from_error()
check(r["success"] and state() == PadState.OPEN, f"reset -> OPEN: {r['message']}")

print("\n=== 5. Stopped while a dock command is in flight ===")
dock.sent.clear()
check(pad.close()["success"], "close accepted")
check(wait_for(lambda: "PROPCYCLE" in dock.sent, 4.0), "PROPCYCLE sent")
r, took = timed_stop()
st = pad.get_status()
check(took < 3.0 and thread_gone(), f"stop returns promptly and the sequence is gone ({took:.2f}s)")
check(st.state == PadState.ERROR and st.error_message == "Emergency stop activated", f"ERROR: {st.error_message!r}")
check("RESET" in dock.sent, "RESET sent to the dock controller")
r = pad.reset_from_error()
check(r["success"] and state() == PadState.OPEN, f"reset -> OPEN: {r['message']}")

print("\n=== 6. Physical E-stop: held = locked, release = reset, also between limits ===")
between()
check(pad.close()["success"], "close accepted")
check(wait_for(lambda: state() == PadState.CLOSING_SLIDE, 5.0), f"slide is closing (got {state().value})")
pad.set_external_estop(True, "Physical E-stop pressed")
st = pad.get_status()
check(st.external_estop and st.state == PadState.ERROR and thread_gone(), "pressed: stopped and locked")
for name in ("open", "close", "toggle", "reset_from_error"):
    check(getattr(pad, name)()["success"] is False, f"{name}() refused while held")
check(pad.emergency_stop()["success"] and pad.get_status().external_estop, "software stop while held: accepted, still locked")
r = pad.set_external_estop(False)
st = pad.get_status()
check(r["success"] and not st.external_estop and st.state == PadState.STOPPED,
      f"released between limits -> STOPPED (got {st.state.value}): {r['message']}")
closed()
check(pad.close()["success"] and wait_for(lambda: state() == PadState.CLOSED, 8.0), "close finishes -> CLOSED")

gpio.cleanup()
print()
if FAILURES:
    print(f"{len(FAILURES)} FAILURE(S)"); sys.exit(1)
print("ALL PASSED")
