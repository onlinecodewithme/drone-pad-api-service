"""
Drone Pad API Service — Motor Controller

Provides mid-level motor operations: stepping loops that respect
cancellation, pause/resume, limit switches, and timeout watchdogs.
"""

from __future__ import annotations

import logging
import time
import threading
from typing import Callable, Optional

from config import MotorId, Direction, Settings
from gpio_manager import GPIOManager

logger = logging.getLogger(__name__)



# Fast moves (speed_factor > 1) first run _FAST_CAL_STEPS steps at the
# configured delay and time them. Each step also costs Python loop and GPIO
# overhead (~90 us measured on the lift) on top of its delay, so halving
# the delay alone gives only ~1.75x. The measured overhead is subtracted, so
# the real step rate is speed_factor x the normal one. Then the move
# accelerates to that rate over _FAST_RAMP_STEPS steps (~0.2-0.3 s).
_FAST_CAL_STEPS = 50
_FAST_RAMP_STEPS = 500
_FAST_MAX_OVERHEAD_US = 200

class MotorTimeoutError(Exception):
    """Raised when a motor operation exceeds its configured timeout."""
    pass


class MotorCancelledError(Exception):
    """Raised when a motor operation is cancelled by an interrupt."""
    pass


class MotorController:
    """
    Controls stepper motor operations with safety features.

    Each run_until_limit call:
      - Steps the motor continuously until a limit switch triggers
      - Respects a cancel_event (for open→close interrupts)
      - Respects a pause_event (for toggle pause/resume)
      - Enforces a timeout watchdog
      - Properly enables/disables the motor driver
    """

    def __init__(self, gpio: GPIOManager, settings: Settings) -> None:
        self._gpio = gpio
        self._settings = settings

    def run_until_limit(
        self,
        motor_id: MotorId,
        direction: Direction,
        limit_check: Callable[[], bool],
        cancel_event: threading.Event,
        pause_event: threading.Event,
        speed_factor: float = 1.0,
    ) -> bool:
        """
        Step the motor until the limit switch triggers.

        Args:
            motor_id:     Which motor to drive.
            direction:    Direction to rotate.
            limit_check:  Callable returning True when the target limit
                          switch is triggered.
            cancel_event: If set, abort immediately (interrupt scenario).
            pause_event:  If cleared, pause stepping. If set, resume.
                          Starts in "set" (running) state.
            speed_factor: Multiple of the configured speed. 1.0 = the
                          configured step_delay_us. Above 1.0 (the
                          empty-pad fast moves) the move starts at the
                          configured speed and ramps up linearly over
                          _FAST_RAMP_STEPS steps, so the motor doesn't
                          stall starting cold at the higher rate.

        Returns:
            True if the limit switch was reached successfully.

        Raises:
            MotorTimeoutError: If the operation exceeds the configured
                               timeout without reaching the limit.
            MotorCancelledError: If the cancel_event was set.
        """
        config = self._settings.get_motor_config(motor_id)
        step_count = 0
        start_time = time.monotonic()

        fast = speed_factor > 1.0
        base_delay = config.step_delay_us
        fast_delay = base_delay  # set after calibration, see _FAST_CAL_STEPS
        cal_from: Optional[int] = 0  # step calibration (re)started at; None once done
        cal_times: list = []  # perf_counter() at each calibration step
        cal_done_at = 0

        logger.info(
            "Motor %s starting: direction=%s, timeout=%.1fs, speed=%.2fx",
            motor_id.value, direction.name, config.timeout_seconds, speed_factor if fast else 1.0,
        )

        # Check if already at the target limit before starting. Uses a
        # patient, multi-sample confirmation (not a single instantaneous
        # read) — this hardware has a known wiring-reliability issue where
        # a switch can briefly, spuriously misreport as triggered, which
        # would otherwise skip the motor move entirely on a single glitch
        # and leave the pad not actually where the caller thinks it is.
        if self._gpio.confirmed(limit_check):
            logger.info(
                "Motor %s: limit switch already triggered — skipping",
                motor_id.value,
            )
            return True

        # Configure and enable the motor
        self._gpio.set_direction(motor_id, direction)
        self._gpio.enable_motor(motor_id)

        try:
            while True:
                # --- Check cancellation ---
                if cancel_event.is_set():
                    logger.info(
                        "Motor %s: operation cancelled after %d steps",
                        motor_id.value, step_count,
                    )
                    raise MotorCancelledError(
                        f"Motor {motor_id.value} cancelled after {step_count} steps"
                    )

                # --- Check pause ---
                if not pause_event.is_set():
                    logger.info("Motor %s: PAUSED at step %d", motor_id.value, step_count)
                    # Wait until resumed or cancelled
                    while not pause_event.is_set():
                        if cancel_event.is_set():
                            raise MotorCancelledError(
                                f"Motor {motor_id.value} cancelled while paused"
                            )
                        time.sleep(0.01)  # 10ms poll interval while paused
                    logger.info("Motor %s: RESUMED at step %d", motor_id.value, step_count)
                    if fast and cal_from is not None:
                        cal_from = step_count  # the gap over the pause would skew the timing — measure again

                # --- Check timeout (exclude paused time) ---
                elapsed = time.monotonic() - start_time
                if elapsed > config.timeout_seconds:
                    logger.error(
                        "Motor %s: TIMEOUT after %.1fs and %d steps",
                        motor_id.value, elapsed, step_count,
                    )
                    raise MotorTimeoutError(
                        f"Motor {motor_id.value} timed out after "
                        f"{elapsed:.1f}s and {step_count} steps"
                    )

                # --- Step ---
                if fast:
                    if cal_from is not None and step_count == cal_from:
                        cal_times = []
                    if cal_from is not None:
                        cal_times.append(time.perf_counter())
                    if cal_from is not None and step_count == cal_from + _FAST_CAL_STEPS:
                        # Median step period: robust to the slow first steps and
                        # to an occasional scheduler preemption.
                        gaps = sorted(b - a for a, b in zip(cal_times, cal_times[1:]))
                        real_us = gaps[len(gaps) // 2] * 1e6
                        # Capped: a scheduling hiccup mustn't read as huge overhead
                        # and push the fast delay down to the floor.
                        overhead = min(max(0.0, real_us - base_delay), _FAST_MAX_OVERHEAD_US)
                        fast_delay = int((base_delay + overhead) / speed_factor - overhead)
                        cal_done_at = step_count
                        cal_from = None
                        logger.info(
                            "Motor %s: normal step %.0f µs (%d delay + %.0f overhead) -> fast delay %d µs",
                            motor_id.value, real_us, base_delay, overhead, fast_delay,
                        )
                    ramp = 0.0 if cal_from is not None else min(
                        (step_count - cal_done_at) / _FAST_RAMP_STEPS, 1.0)
                    self._gpio.step_pulse(
                        motor_id, step_delay_us=int(base_delay - (base_delay - fast_delay) * ramp)
                    )
                else:
                    self._gpio.step_pulse(motor_id)
                step_count += 1

                # --- Check limit switch ---
                if limit_check():
                    elapsed = time.monotonic() - start_time
                    logger.info(
                        "Motor %s: limit switch reached after %d steps (%.2fs)",
                        motor_id.value, step_count, elapsed,
                    )
                    return True

        finally:
            # Always disable the motor driver when done
            self._gpio.disable_motor(motor_id)
            logger.debug("Motor %s: driver disabled", motor_id.value)

    def emergency_stop(self) -> None:
        """Immediately disable all motor drivers."""
        logger.warning("EMERGENCY STOP — disabling all motors")
        self._gpio.disable_all_motors()
