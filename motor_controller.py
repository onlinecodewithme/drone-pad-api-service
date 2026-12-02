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

# Soft start: every move (and every resume after a pause) starts at
# 1/_START_SLOWDOWN of its speed and accelerates linearly to it over
# _START_RAMP_STEPS steps (~0.4 s on the slide). A stepper commanded
# straight to full rate from standstill bangs and can slip steps.
_START_SLOWDOWN = 3.0
_START_RAMP_STEPS = 400

# Motors with a step pulser (MotorConfig.use_pulser): the helper process
# makes the pulses, this module only tells it the speed and watches the limit
# switch. A move starts at 1/_START_SLOWDOWN of its speed and reaches it in
# _PULSER_RAMP_S. The loop below polls every _PULSER_POLL_S.
_PULSER_RAMP_S = 0.5
_PULSER_POLL_S = 0.001
_PULSER_ENABLE_SETTLE_S = 0.05   # driver enable -> first pulse
_PULSER_START_GRACE_S = 0.3      # helper must be pulsing this soon after run()


class MotorTimeoutError(Exception):
    """Raised when a motor operation exceeds its configured timeout."""
    pass


class MotorCancelledError(Exception):
    """Raised when a motor operation is cancelled by an interrupt."""
    pass


class MotorPulserError(Exception):
    """Raised when the step pulser helper stops pulsing during a move."""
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
                          empty-pad fast moves) the move reaches the
                          configured speed first, then ramps up linearly
                          over _FAST_RAMP_STEPS steps.

        Every move soft-starts (see _START_SLOWDOWN), and again after a
        pause.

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

        # A speed-up never takes the step period below the motor's verified one.
        if config.min_step_delay_us and config.step_delay_us / speed_factor < config.min_step_delay_us:
            speed_factor = max(1.0, config.step_delay_us / config.min_step_delay_us)

        fast = speed_factor > 1.0
        base_delay = config.step_delay_us
        fast_delay = base_delay  # set after calibration, see _FAST_CAL_STEPS
        ramp_from = 0  # step the soft start (re)started at
        # Step calibration (re)starts at, after the soft start; None once done.
        cal_from: Optional[int] = _START_RAMP_STEPS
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

        pulser = self._gpio.pulser(motor_id)
        if pulser is not None:
            return self._run_with_pulser(
                pulser, motor_id, direction, limit_check, cancel_event, pause_event,
                speed_factor, start_time,
            )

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
                    ramp_from = step_count  # the motor stood still — soft-start again
                    if fast and cal_from is not None:
                        cal_from = step_count + _START_RAMP_STEPS  # measure again, at full speed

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
                delay: Optional[int] = None  # None = the configured delay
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
                    delay = int(base_delay - (base_delay - fast_delay) * ramp)
                started = (step_count - ramp_from) / _START_RAMP_STEPS
                if started < 1.0:
                    # Speed rises linearly from 1/_START_SLOWDOWN of the target.
                    target = base_delay if delay is None else delay
                    delay = int(target * _START_SLOWDOWN / (1.0 + (_START_SLOWDOWN - 1.0) * started))
                self._gpio.step_pulse(motor_id, step_delay_us=delay)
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

    def _run_with_pulser(
        self,
        pulser,
        motor_id: MotorId,
        direction: Direction,
        limit_check: Callable[[], bool],
        cancel_event: threading.Event,
        pause_event: threading.Event,
        speed_factor: float,
        start_time: float,
    ) -> bool:
        """
        run_until_limit() for a motor whose pulses come from the step pulser
        helper. Same contract: cancel, pause/resume, timeout, limit switch.
        """
        config = self._settings.get_motor_config(motor_id)
        pps = 1e6 / config.step_delay_us * speed_factor
        start_pps = pps / _START_SLOWDOWN
        step_count = 0   # pulses of the finished runs; pulser.steps holds the current run's
        late = 0
        worst_us = 0.0

        def halt_and_count() -> None:
            nonlocal step_count, late, worst_us
            pulser.stop()
            step_count += pulser.steps
            late += pulser.late
            worst_us = max(worst_us, pulser.worst_late_us)

        self._gpio.set_direction(motor_id, direction)
        self._gpio.enable_motor(motor_id)
        time.sleep(_PULSER_ENABLE_SETTLE_S)

        running = False
        try:
            pulser.run(pps, start_pps, _PULSER_RAMP_S)
            running = True
            run_started = time.monotonic()
            while True:
                if cancel_event.is_set():
                    halt_and_count()
                    running = False
                    logger.info("Motor %s: operation cancelled after %d steps", motor_id.value, step_count)
                    raise MotorCancelledError(f"Motor {motor_id.value} cancelled after {step_count} steps")

                if not pause_event.is_set():
                    halt_and_count()
                    running = False
                    logger.info("Motor %s: PAUSED at step %d", motor_id.value, step_count)
                    while not pause_event.is_set():
                        if cancel_event.is_set():
                            raise MotorCancelledError(f"Motor {motor_id.value} cancelled while paused")
                        time.sleep(0.01)
                    logger.info("Motor %s: RESUMED at step %d", motor_id.value, step_count)
                    pulser.run(pps, start_pps, _PULSER_RAMP_S)   # soft-start again
                    running = True
                    run_started = time.monotonic()

                elapsed = time.monotonic() - start_time
                if elapsed > config.timeout_seconds:
                    halt_and_count()
                    running = False
                    logger.error("Motor %s: TIMEOUT after %.1fs and %d steps", motor_id.value, elapsed, step_count)
                    raise MotorTimeoutError(
                        f"Motor {motor_id.value} timed out after {elapsed:.1f}s and {step_count} steps"
                    )

                if limit_check():
                    halt_and_count()
                    running = False
                    logger.info(
                        "Motor %s: limit switch reached after %d steps (%.2fs)",
                        motor_id.value, step_count, time.monotonic() - start_time,
                    )
                    return True

                if not pulser.alive or (
                    not pulser.active and time.monotonic() - run_started > _PULSER_START_GRACE_S
                ):
                    why = "helper process died" if not pulser.alive else (
                        "keepalive lost" if pulser.keepalive_lost else "helper is not pulsing")
                    raise MotorPulserError(f"Motor {motor_id.value}: step pulser stopped ({why})")

                pulser.keepalive()
                time.sleep(_PULSER_POLL_S)
        finally:
            if running:
                halt_and_count()
            else:
                pulser.stop()
            self._gpio.disable_motor(motor_id)
            logger.info(
                "Motor %s: %.0f pulses/s, %d pulses sent, %d late (worst %.0f µs)",
                motor_id.value, pps, step_count, late, worst_us,
            )

    def emergency_stop(self) -> None:
        """Immediately disable all motor drivers."""
        logger.warning("EMERGENCY STOP — disabling all motors")
        self._gpio.disable_all_motors()
