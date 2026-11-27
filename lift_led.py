"""
Drone Pad API Service — Lift LED

Lights the pad's LED strip while the pad is fully lifted. The strip is
switched by a relay on the ESP32 dock controller (LEDON / LEDOFF over USB
serial); the lift's up limit switch is on the Pi. This task polls that
switch and keeps the relay matching it:

    lift up limit triggered  -> LED on
    lift up limit released   -> LED off

The firmware's own reply (LED:ON / LED:OFF, or LED= in STATUS) is the
confirmation. Until it confirms, the command is re-sent every
`resend_interval_s`, which also restores the light after an ESP32 reboot or
a serial reconnect.
"""

from __future__ import annotations

import asyncio
import logging
from typing import Optional

from docking_controller import DockingController, DockingError
from gpio_manager import GPIOManager

logger = logging.getLogger(__name__)


class LiftLed:
    def __init__(
        self,
        gpio: GPIOManager,
        docking: DockingController,
        poll_interval_s: float = 0.05,
        resend_interval_s: float = 2.0,
    ) -> None:
        self._gpio = gpio
        self._docking = docking
        self._poll_interval = max(0.01, poll_interval_s)
        self._resend_interval = resend_interval_s
        self._task: Optional[asyncio.Task] = None
        self._lifted: Optional[bool] = None
        self._warned_unsupported = False

    def start(self) -> None:
        if self._task is None:
            self._task = asyncio.create_task(self._run(), name="lift-led")

    async def stop(self, switch_off: bool = True) -> None:
        task, self._task = self._task, None
        if task is not None:
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass
        if switch_off and self._docking.led_supported and self._docking.led_on is not False:
            try:
                await self._docking.set_led(False)
            except DockingError as exc:
                logger.warning("Could not switch the LED strip off at shutdown: %s", exc)

    def status(self) -> dict:
        return {
            "lifted": self._lifted,
            "led_on": self._docking.led_on,
            "supported": self._docking.led_supported,
        }

    async def _run(self) -> None:
        loop = asyncio.get_running_loop()
        last_sent_at = float("-inf")
        last_sent: Optional[bool] = None
        while True:
            try:
                lifted = self._gpio.is_lift_upper_triggered()
                if lifted != self._lifted:
                    logger.info("Lift up limit %s — LED strip %s",
                                "triggered" if lifted else "released", "ON" if lifted else "OFF")
                    self._lifted = lifted

                if not self._docking.is_connected:
                    last_sent = None
                elif not self._docking.led_supported:
                    if not self._warned_unsupported:
                        logger.warning("Dock controller firmware has no LEDON/LEDOFF — "
                                       "reflash it to drive the LED strip")
                        self._warned_unsupported = True
                elif self._docking.led_on != lifted:
                    now = loop.time()
                    # Send at once on a change; re-send only if still unconfirmed.
                    if lifted != last_sent or now - last_sent_at >= self._resend_interval:
                        last_sent, last_sent_at = lifted, now
                        await self._docking.set_led(lifted)
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                logger.warning("Lift LED update failed: %s", exc)
            await asyncio.sleep(self._poll_interval)
