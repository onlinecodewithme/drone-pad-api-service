#!/usr/bin/env python3
"""
Slide motor diagnostic — find out WHY the slide motor runs rough.

Standalone: drives the slide's TB6600 directly with lgpio, reads no limit
switches. Only use it with the motor free to turn. drone-pad.service must be
stopped first (it holds the pins), and it needs root for real-time priority:

    sudo systemctl stop drone-pad
    sudo venv/bin/python tools/slide_motor_diag.py
    sudo systemctl start drone-pad

What it does:

  1. Pin check (no motion). Drives STEP, DIR and ENA low and high and reads
     the real pad level back. A damaged GPIO pad (this Pi has had two) shows
     up here.
  2. Speed stages. Turns the motor at a series of constant speeds, slowest
     first, with a pause between them. Every pulse is timestamped, and each
     stage reports how evenly the pulses really went out. The process runs
     alone on one core at real-time priority, so the pulses are as clean as
     this Pi can make them.

How to read it — watch/feel the motor during each stage:

  rough at EVERY speed, even the slowest, pulses reported clean
      -> not software. Motor wiring (a phase open, or the two coils mixed
         up across A/B), the driver, or its current setting.
  smooth when slow, rough only around one speed
      -> resonance. Use finer microstepping and/or avoid that speed.
  smooth here at all speeds, rough only in the service
      -> pulse timing in the service.

Stop with Ctrl+C. On exit pulses stop and ENA goes back to its old level.
"""

import argparse
import gc
import os
import signal
import subprocess
import sys
import time

import lgpio

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from config import load_settings  # noqa: E402

GPIO_CHIP = 0
RT_CPU = 3            # core the pulse loop is pinned to
SPIN_MARGIN_S = 120e-6  # sleep until this close to the deadline, then busy-wait

_stop = False


def _on_signal(_signum, _frame):
    global _stop
    _stop = True


def pad_level(pin: int):
    """The pin's real pad level as pinctrl sees it (1, 0 or None)."""
    try:
        out = subprocess.run(["pinctrl", "get", str(pin)], capture_output=True, text=True, timeout=2).stdout
        if "| hi" in out:
            return 1
        if "| lo" in out:
            return 0
    except Exception:
        pass
    return None


def wait_until(deadline: float) -> None:
    """Sleep most of the way (lets the rest of the core breathe), spin the rest."""
    remaining = deadline - time.perf_counter()
    if remaining > SPIN_MARGIN_S + 50e-6:
        time.sleep(remaining - SPIN_MARGIN_S)
    while time.perf_counter() < deadline:
        pass


def run_stage(h, step_pin, pps_from, pps_to, seconds, record):
    """
    Pulse at a rate going linearly from pps_from to pps_to over `seconds`.
    Appends (rising-edge time, commanded period) to `record`. 50 % duty.
    """
    start = time.perf_counter()
    t = start
    while not _stop:
        frac = (t - start) / seconds
        if frac >= 1.0:
            break
        period = 1.0 / (pps_from + (pps_to - pps_from) * frac)
        lgpio.gpio_write(h, step_pin, 1)
        now = time.perf_counter()
        record.append((now, period))
        wait_until(now + period / 2)
        lgpio.gpio_write(h, step_pin, 0)
        t = now + period
        wait_until(t)


def report(name, record):
    if len(record) < 20:
        print(f"    {name}: too few pulses to judge")
        return True
    late = sorted((record[i + 1][0] - record[i][0] - record[i][1]) * 1e6 for i in range(len(record) - 1))
    period_us = record[-1][1] * 1e6
    n = len(late)
    bad = sum(1 for e in late if e > period_us * 0.25)
    clean = bad == 0
    print(f"    pulses {n + 1}, period {period_us:.0f} us | late by: median {late[n // 2]:.0f} us, "
          f"p99 {late[int(n * 0.99)]:.0f} us, worst {late[-1]:.0f} us | "
          f"{bad} pulses late by >25 % of a period -> {'CLEAN' if clean else 'NOT clean'}")
    return clean


def main() -> int:
    ap = argparse.ArgumentParser(description="Slide motor diagnostic (motor must be free to turn)")
    ap.add_argument("--microsteps", type=int, default=4,
                    help="microstep setting on the TB6600 DIP switches, only used to print RPM (default 4)")
    ap.add_argument("--speeds", default="100,200,400,800,1333,2000",
                    help="stage speeds in pulses/s (default 100,200,400,800,1333,2000; "
                         "the service uses 1333 normal and 2000 fast)")
    ap.add_argument("--seconds", type=float, default=4.0, help="length of each constant-speed stage (default 4)")
    ap.add_argument("--dir-level", type=int, choices=[0, 1], default=0, help="raw DIR level (0 = open, 1 = close)")
    ap.add_argument("--pulses", type=int, default=0,
                    help="instead of the speed stages, send exactly this many pulses slowly and stop. "
                         "Mark the shaft: 200 x microsteps pulses must be exactly one turn.")
    ap.add_argument("--climb", action="store_true",
                    help="run the --speeds as one continuous climb without stopping in between, "
                         "to find the speed where the motor stalls")
    ap.add_argument("--pins-only", action="store_true", help="only do the pin check, no motion")
    args = ap.parse_args()

    s = load_settings()
    step_pin, dir_pin, ena_pin = s.opening_motor_pins.step, s.opening_motor_pins.direction, s.opening_motor_pins.enable
    enable = 0 if s.opening_motor_config.enable_active_low else 1
    speeds = [float(x) for x in args.speeds.split(",")]
    pulses_per_rev = 200 * args.microsteps

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    ena_before = pad_level(ena_pin)
    restore = ena_before if ena_before is not None else 1 - enable

    h = lgpio.gpiochip_open(GPIO_CHIP)
    claimed = []
    try:
        try:
            lgpio.gpio_claim_output(h, ena_pin, 1 - enable); claimed.append(ena_pin)
            lgpio.gpio_claim_output(h, step_pin, 0); claimed.append(step_pin)
            lgpio.gpio_claim_output(h, dir_pin, args.dir_level); claimed.append(dir_pin)
        except lgpio.error as exc:
            print(f"Could not claim GPIO ({exc}). Stop the service first: sudo systemctl stop drone-pad", file=sys.stderr)
            return 1

        # ---- 1. pin check ------------------------------------------------
        print(f"== 1. Pin check (driver disabled, no motion): STEP GPIO{step_pin}, DIR GPIO{dir_pin}, ENA GPIO{ena_pin}")
        pins_ok = True
        for name, pin in (("STEP", step_pin), ("DIR", dir_pin)):
            got = []
            for level in (1, 0, 1, 0):
                lgpio.gpio_write(h, pin, level)
                time.sleep(0.05)
                got.append(pad_level(pin))
            ok = got == [1, 0, 1, 0]
            pins_ok &= ok
            print(f"    {name}: drove 1,0,1,0 -> pad read {got}  {'ok' if ok else 'FAULT: pad does not follow'}")
        lgpio.gpio_write(h, dir_pin, args.dir_level)
        lgpio.gpio_write(h, ena_pin, enable)
        time.sleep(0.05)
        ena_on = pad_level(ena_pin)
        lgpio.gpio_write(h, ena_pin, 1 - enable)
        time.sleep(0.05)
        ena_off = pad_level(ena_pin)
        ok = (ena_on, ena_off) == (enable, 1 - enable)
        pins_ok &= ok
        print(f"    ENA: enabled -> pad {ena_on}, disabled -> pad {ena_off}  {'ok' if ok else 'FAULT: pad does not follow'}")
        if args.pins_only or _stop:
            return 0 if pins_ok else 2

        # ---- 2. speed stages ---------------------------------------------
        rt = "no (not root) — pulses may be uneven, run with sudo"
        try:
            os.sched_setaffinity(0, {RT_CPU})
            os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(80))
            rt = f"yes (SCHED_FIFO on core {RT_CPU})"
        except (PermissionError, OSError):
            pass
        gc.disable()

        if args.pulses:
            # Exactly N pulses, slowly: mark the shaft and see how far it turns.
            print(f"== 2. Sending exactly {args.pulses} pulses at 400 pulses/s. "
                  f"At 1/{args.microsteps} microstep that is {args.pulses / pulses_per_rev:.2f} turns.")
            lgpio.gpio_write(h, ena_pin, enable)
            time.sleep(0.3)
            sent = 0
            t = time.perf_counter()
            while sent < args.pulses and not _stop:
                lgpio.gpio_write(h, step_pin, 1)
                wait_until(t + 0.00125)
                lgpio.gpio_write(h, step_pin, 0)
                t += 0.0025
                wait_until(t)
                sent += 1
            print(f"    sent {sent} pulses. Holding 3 s so you can read the mark.")
            time.sleep(3)
            return 0

        if args.climb:
            # One continuous run: hold each speed, then ramp straight to the
            # next without stopping. Finds the speed where the motor stalls.
            print(f"== 2. Speed climb, {args.seconds:.0f} s per speed, 1 s ramp between, DIR={args.dir_level}, "
                  f"real-time priority: {rt}")
            lgpio.gpio_write(h, ena_pin, enable)
            time.sleep(0.3)
            t0 = time.perf_counter()
            junk = []
            run_stage(h, step_pin, 100.0, speeds[0], 1.0, junk)
            for i, pps in enumerate(speeds, 1):
                if _stop:
                    break
                print(f"  [{time.perf_counter() - t0:5.1f} s] stage {i}/{len(speeds)}: {pps:.0f} pulses/s = "
                      f"{pps / pulses_per_rev * 60:.0f} RPM", flush=True)
                rec = []
                run_stage(h, step_pin, pps, pps, args.seconds, rec)
                report(f"stage {i}", rec)
                sys.stdout.flush()
                if i < len(speeds):
                    run_stage(h, step_pin, pps, speeds[i], 1.0, junk)
            if rec:
                run_stage(h, step_pin, rec[-1][1] ** -1, 100.0, 2.0, junk)
            return 0

        print(f"== 2. Speed stages, {args.seconds:.0f} s each, DIR={args.dir_level}, real-time priority: {rt}")

        lgpio.gpio_write(h, ena_pin, enable)
        time.sleep(0.3)
        all_clean = True
        for i, pps in enumerate(speeds, 1):
            if _stop:
                break
            rpm = pps / pulses_per_rev * 60
            print(f"  stage {i}/{len(speeds)}: {pps:.0f} pulses/s = {rpm:.0f} RPM at 1/{args.microsteps} microstep", flush=True)
            ramp = []
            run_stage(h, step_pin, min(100.0, pps), pps, 0.6, ramp)       # ramp up
            rec = []
            run_stage(h, step_pin, pps, pps, args.seconds, rec)            # constant speed
            run_stage(h, step_pin, pps, min(100.0, pps), 0.4, ramp)       # ramp down
            all_clean &= report(f"stage {i}", rec)
            sys.stdout.flush()
            t_end = time.perf_counter() + 1.5                              # pause, motor holding
            while not _stop and time.perf_counter() < t_end:
                time.sleep(0.05)

        print("== Result")
        print(f"    pins: {'all follow' if pins_ok else 'FAULT, see above'}")
        print(f"    pulses: {'clean in every stage' if all_clean else 'NOT clean in at least one stage, see above'}")
        return 0
    finally:
        try:
            if step_pin in claimed:
                lgpio.gpio_write(h, step_pin, 0)
            if ena_pin in claimed:
                lgpio.gpio_write(h, ena_pin, restore)
        except Exception:
            pass
        for pin in claimed:
            try:
                lgpio.gpio_free(h, pin)
            except Exception:
                pass
        lgpio.gpiochip_close(h)
        print(f"Pulses stopped, ENA restored to {restore}, GPIO released.", flush=True)


if __name__ == "__main__":
    sys.exit(main())
