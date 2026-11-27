"""
Lift LED check — simulation only. No hardware and no real serial port.

A fake ESP32 answers on a pseudo-terminal. The real DockingController and
LiftLed run against it, and the simulated lift up limit is toggled:

    venv/bin/python tests/test_lift_led.py
"""
import asyncio, os, pty, sys, threading, time, tty
from dataclasses import replace

os.environ["DRONE_PAD_SIMULATION"] = "true"
os.environ["DRONE_PAD_SWITCH_ACTIVE_LOW"] = "true"
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from config import load_settings
from gpio_manager import GPIOManager
from docking_controller import DockingController
from lift_led import LiftLed

FAILURES = []


def check(cond, msg):
    print(("  PASS  " if cond else "  FAIL  ") + msg)
    if not cond:
        FAILURES.append(msg)


class FakeEsp32:
    """Line-protocol stand-in for the docking firmware's LED handling."""

    def __init__(self, supports_led=True):
        self.master, slave = pty.openpty()
        tty.setraw(slave)
        self.port = os.ttyname(slave)
        self._slave = slave
        self.supports_led = supports_led
        self.led = False
        self.received = []
        threading.Thread(target=self._run, daemon=True).start()

    def send(self, line):
        os.write(self.master, (line + "\r\n").encode())

    def reboot(self):
        self.led = False
        self.send("=== DOCKING SYSTEM STARTING ===")

    def _run(self):
        buf = b""
        while True:
            try:
                buf += os.read(self.master, 1024)
            except OSError:
                return
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                cmd = line.decode().strip().upper()
                self.received.append(cmd)
                if cmd == "STATUS":
                    extra = f" LED={'ON' if self.led else 'OFF'}" if self.supports_led else ""
                    self.send(f"[STATUS] State=UNDOCKED M1_undock=HIT Prop_close=HIT{extra}")
                elif cmd in ("LEDON", "LEDOFF") and self.supports_led:
                    self.led = cmd == "LEDON"
                    self.send("LED:ON" if self.led else "LED:OFF")
                elif cmd:
                    self.send("Unknown command. Valid: ...")


async def wait_for(cond, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if cond():
            return True
        await asyncio.sleep(0.02)
    return cond()


async def run(supports_led):
    settings = load_settings()
    esp = FakeEsp32(supports_led=supports_led)
    gpio = GPIOManager(settings)
    gpio.initialize()
    upper = settings.limit_switch_pins.lift_upper
    dock = DockingController(replace(settings.docking_config, port=esp.port, connect_timeout_seconds=3.0))
    await dock.connect()
    led = LiftLed(gpio, dock, poll_interval_s=0.02, resend_interval_s=0.5)
    led.start()
    try:
        if not supports_led:
            gpio.sim_trigger_switch(upper, True)
            await asyncio.sleep(0.5)
            check(not dock.led_supported, "old firmware: LED support not detected")
            check(not any(c.startswith("LED") for c in esp.received),
                  "old firmware: no LEDON/LEDOFF ever sent")
            return

        check(dock.led_supported, "LED support detected from STATUS")
        await asyncio.sleep(0.2)
        check(not esp.led and not any(c.startswith("LED") for c in esp.received),
              "pad not lifted: LED stays off, nothing sent")

        gpio.sim_trigger_switch(upper, True)
        check(await wait_for(lambda: esp.led and dock.led_on), "lift up limit triggered -> LED ON")

        esp.reboot()
        check(await wait_for(lambda: esp.led and dock.led_on), "ESP32 reboot while lifted -> LED back ON")

        gpio.sim_trigger_switch(upper, False)
        check(await wait_for(lambda: not esp.led and dock.led_on is False), "lift up limit released -> LED OFF")

        n = len(esp.received)
        await asyncio.sleep(0.8)
        check(len(esp.received) == n, "steady state: no repeated commands")

        gpio.sim_trigger_switch(upper, True)
        check(await wait_for(lambda: esp.led), "lifted again -> LED ON")
    finally:
        await led.stop()
        if supports_led:
            check(await wait_for(lambda: not esp.led), "service shutdown -> LED OFF")
        await dock.disconnect()
        gpio.cleanup()


print("Firmware with LED support:")
asyncio.run(run(True))
print("Old firmware (no LED support):")
asyncio.run(run(False))
print("\nFAILED: %d" % len(FAILURES) if FAILURES else "\nALL PASSED")
sys.exit(1 if FAILURES else 0)
