"""
Drone Pad API Service — Step Pulser

Generates a stepper's STEP pulses in a separate, single-threaded, real-time
process, so the pulse train stays even while the Pi is busy.

Why a separate process: the service is multi-threaded Python on a Pi shared
with the robot's other software. A stepping loop inside the service gets
paused by the kernel and by the service's own threads several times a second
for up to 5-7 ms (measured, December 2026). At 150 RPM each such gap is a
dead stop followed by an instant jump back to speed: the motor shakes. A
process of its own, alone on its thread, at SCHED_FIFO priority and pinned to
one core, sent the same pulses with 8 late out of 464,734. See
docs/slide-motor-vibration.md.

Two halves in this file:

  StepPulser     used by the service (GPIOManager owns one per motor)
  _child_main()  the helper process: `python step_pulser.py <fd> <pin> <core>`

They share a small block of memory (a memfd handed to the child): the
service writes the wanted speed, the child writes back what it did. The child
owns the STEP line; DIR and ENA stay with the service.

Safety: while a move runs, the service refreshes a keepalive stamp. If it
goes stale for KEEPALIVE_S (service hung or gone) the child stops pulsing by
itself. The child also exits when its parent is gone.
"""

from __future__ import annotations

import gc
import logging
import mmap
import os
import signal
import subprocess
import sys
import time
from typing import Optional

logger = logging.getLogger(__name__)

GPIO_CHIP = 0
RT_PRIORITY = 80
KEEPALIVE_S = 0.5        # child stops a move when the service has been silent this long
_SPIN_MARGIN_S = 120e-6  # child sleeps until this close to a deadline, then busy-waits

# Shared block: 8-byte slots, numbered. Written by the service:
_TARGET = 0       # d  wanted speed in pulses/s; 0 = stop
_KEEPALIVE = 1    # d  time.monotonic() of the service's last sign of life
_START = 2       # d  speed a move starts at, pulses/s
_RAMP = 3        # d  seconds to go from one speed to the next
# Written by the child:
_ACTIVE = 4      # q  1 while pulsing
_STEPS = 5       # q  pulses sent in the current/last move
_LATE = 6        # q  of those, pulses late by more than 25 % of their period
_WORST = 7       # d  worst lateness in the current/last move, seconds
_READY = 8       # q  1 = child is up and holds the pin, -1 = it failed
_RT = 9          # q  1 = child got real-time priority
_LOST = 10        # q  1 = the last move ended because the keepalive went stale
_SIZE = 11 * 8

# Values are read and written through memoryviews cast to 'd' and 'q': one
# 8-byte store each. struct.pack_into() must NOT be used on the shared block:
# it zeroes the slot before writing it, and the other process then reads 0
# now and then (measured: 1 read in 1000). A keepalive read as 0 made the
# helper stop the motor a second into a move.


def _views(buf):
    """(doubles, int64s) views on the shared block; index = slot offset // 8."""
    view = memoryview(buf)
    return view.cast("d"), view.cast("q")


class StepPulser:
    """Service-side handle on one pulse-generating helper process."""

    def __init__(self, step_pin: int, core: int, name: str = "") -> None:
        self._pin = step_pin
        self._core = core
        self._name = name or f"GPIO{step_pin}"
        self._buf: Optional[mmap.mmap] = None
        self._dv = None   # the block as doubles
        self._qv = None   # the block as int64s
        self._proc: Optional[subprocess.Popen] = None

    # ----- lifecycle -----

    def start(self, timeout_s: float = 5.0) -> bool:
        """Start the helper and wait until it holds the pin. False if it could not."""
        fd = os.memfd_create("step_pulser")
        try:
            os.ftruncate(fd, _SIZE)
            self._buf = mmap.mmap(fd, _SIZE)
            self._dv, self._qv = _views(self._buf)
            self._proc = subprocess.Popen(
                [sys.executable, os.path.abspath(__file__), str(fd), str(self._pin), str(self._core)],
                pass_fds=(fd,),
                stdin=subprocess.DEVNULL,
            )
        finally:
            os.close(fd)

        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            ready = self._q(_READY)
            if ready == 1:
                logger.info(
                    "Step pulser %s: helper pid %d holds GPIO %d, real-time priority: %s",
                    self._name, self._proc.pid, self._pin,
                    f"yes (core {self._core})" if self.realtime else "NO — pulses may be uneven",
                )
                return True
            if ready == -1 or self._proc.poll() is not None:
                break
            time.sleep(0.01)
        logger.error("Step pulser %s: helper did not start", self._name)
        self.close()
        return False

    def close(self) -> None:
        """Stop pulsing and end the helper (it releases the pin on its way out)."""
        if self._buf is not None:
            self._put_d(_TARGET, 0.0)
        if self._proc is not None:
            if self._proc.poll() is None:
                self._proc.terminate()
                try:
                    self._proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    self._proc.kill()
                    self._proc.wait(timeout=2.0)
            self._proc = None
        if self._buf is not None:
            dv, qv, self._dv, self._qv = self._dv, self._qv, None, None
            dv.release()
            qv.release()
            self._buf.close()
            self._buf = None

    # ----- motion -----

    def run(self, pps: float, start_pps: float, ramp_s: float) -> None:
        """Start pulsing: from start_pps up to pps over ramp_s seconds."""
        self.keepalive()
        # Clear the last move's counters now: a move stopped before the
        # helper has picked it up must not report the previous move's.
        self._qv[_STEPS] = 0
        self._qv[_LATE] = 0
        self._dv[_WORST] = 0.0
        self._put_d(_START, start_pps)
        self._put_d(_RAMP, ramp_s)
        self._put_d(_TARGET, pps)

    def keepalive(self) -> None:
        """Must be called at least every KEEPALIVE_S while a move runs."""
        self._put_d(_KEEPALIVE, time.monotonic())

    def halt(self) -> None:
        """Ask for a stop and return at once (for emergency stop from any thread)."""
        if self._buf is not None:
            self._put_d(_TARGET, 0.0)

    def stop(self, wait_s: float = 0.2) -> None:
        """Stop pulsing and wait until the helper confirms the pin is quiet."""
        if self._buf is None:
            return
        self._put_d(_TARGET, 0.0)
        deadline = time.monotonic() + wait_s
        while self._q(_ACTIVE) and self.alive and time.monotonic() < deadline:
            time.sleep(0.0005)

    # ----- state -----

    @property
    def alive(self) -> bool:
        return self._proc is not None and self._proc.poll() is None

    @property
    def active(self) -> bool:
        return bool(self._q(_ACTIVE))

    @property
    def steps(self) -> int:
        return self._q(_STEPS)

    @property
    def late(self) -> int:
        return self._q(_LATE)

    @property
    def worst_late_us(self) -> float:
        return self._d(_WORST) * 1e6

    @property
    def realtime(self) -> bool:
        return self._q(_RT) == 1

    @property
    def keepalive_lost(self) -> bool:
        return self._q(_LOST) == 1

    def _d(self, slot: int) -> float:
        return self._dv[slot] if self._dv is not None else 0.0

    def _q(self, slot: int) -> int:
        return self._qv[slot] if self._qv is not None else 0

    def _put_d(self, slot: int, value: float) -> None:
        if self._dv is not None:
            self._dv[slot] = value


# ---------------------------------------------------------------------------
# Helper process
# ---------------------------------------------------------------------------

_child_stop = False


def _wait_until(deadline: float) -> None:
    """Sleep most of the way (the core stays usable by others), busy-wait the rest."""
    remaining = deadline - time.perf_counter()
    if remaining > _SPIN_MARGIN_S + 50e-6:
        time.sleep(remaining - _SPIN_MARGIN_S)
    while time.perf_counter() < deadline:
        pass


def _child_move(dv, qv, lgpio, handle: int, pin: int) -> None:
    """One move: pulse until the target speed goes to 0 or the keepalive goes stale."""
    perf, mono = time.perf_counter, time.monotonic
    write = lgpio.gpio_write

    qv[_STEPS] = 0
    qv[_LATE] = 0
    dv[_WORST] = 0.0
    qv[_LOST] = 0
    qv[_ACTIVE] = 1

    cur = max(1.0, dv[_START])
    ramp_s = max(0.01, dv[_RAMP])
    goal = None
    ramp_from = cur
    ramp_t0 = 0.0
    steps = late = 0
    worst = 0.0
    prev = prev_period = None
    t = perf()
    try:
        while not _child_stop:
            target = dv[_TARGET]
            if target <= 0:
                break
            if mono() - dv[_KEEPALIVE] > KEEPALIVE_S:
                qv[_LOST] = 1
                break
            if target != goal:               # new speed: ramp to it from where we are
                goal, ramp_from, ramp_t0 = target, cur, t
            frac = (t - ramp_t0) / ramp_s
            cur = goal if frac >= 1.0 else ramp_from + (goal - ramp_from) * frac
            period = 1.0 / cur

            write(handle, pin, 1)
            now = perf()
            if prev is not None:
                lateness = now - prev - prev_period
                if lateness > prev_period * 0.25:
                    late += 1
                if lateness > worst:
                    worst = lateness
            prev, prev_period = now, period
            _wait_until(now + period / 2)
            write(handle, pin, 0)
            steps += 1
            qv[_STEPS] = steps
            # A late pulse is not made up for with a burst: carry on from now.
            t = now + period
            _wait_until(t)
    finally:
        write(handle, pin, 0)
        qv[_STEPS] = steps
        qv[_LATE] = late
        dv[_WORST] = worst
        qv[_ACTIVE] = 0


class _NoGpio:
    """Stands in for lgpio when the helper runs without a pin (tests)."""
    gpio_write = staticmethod(lambda handle, pin, level: None)
    gpio_free = staticmethod(lambda handle, pin: None)
    gpiochip_close = staticmethod(lambda handle: None)


def _child_main(fd: int, pin: int, core: int) -> int:
    global _child_stop

    buf = mmap.mmap(fd, _SIZE)
    os.close(fd)
    dv, qv = _views(buf)
    parent = os.getppid()

    try:
        if pin < 0:
            lgpio, handle = _NoGpio, 0          # dry run for the tests: no pin, timing only
        else:
            import lgpio                         # only the helper touches the pin
            handle = lgpio.gpiochip_open(GPIO_CHIP)
            lgpio.gpio_claim_output(handle, pin, 0)
    except Exception as exc:
        print(f"step_pulser: could not claim GPIO {pin}: {exc}", file=sys.stderr, flush=True)
        qv[_READY] = -1
        return 1

    def _on_signal(_signum, _frame):
        global _child_stop
        _child_stop = True

    signal.signal(signal.SIGTERM, _on_signal)
    signal.signal(signal.SIGINT, signal.SIG_IGN)   # Ctrl+C in a terminal: the service decides

    rt = 0
    try:
        os.sched_setaffinity(0, {core})
        os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(RT_PRIORITY))
        rt = 1
    except (OSError, ValueError) as exc:
        print(f"step_pulser: no real-time priority ({exc}); pulses may be uneven", file=sys.stderr, flush=True)
    gc.disable()
    qv[_RT] = rt
    qv[_READY] = 1

    idle = 0
    try:
        while not _child_stop:
            if dv[_TARGET] > 0 and time.monotonic() - dv[_KEEPALIVE] <= KEEPALIVE_S:
                _child_move(dv, qv, lgpio, handle, pin)
                gc.collect()
                continue
            time.sleep(0.001)
            idle += 1
            if idle % 200 == 0 and os.getppid() != parent:
                break                                   # the service is gone
    finally:
        try:
            lgpio.gpio_write(handle, pin, 0)
            lgpio.gpio_free(handle, pin)
            lgpio.gpiochip_close(handle)
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(_child_main(int(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3])))
