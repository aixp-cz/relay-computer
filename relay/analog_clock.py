#!/usr/bin/env python3
"""Continuous-time analog model of the relay buzzer from clock.py.

The discrete buzzer in clock.py oscillates only because of fixed pull-in and
drop-out tick delays.  Here the same one-relay circuit

    VCC -- K.NC -- K.coil -- GND

is modelled as a physical system: an RL coil, a magnetic force on a spring
loaded armature, and a normally-closed contact with mechanical hysteresis.
The oscillation period is then a physical quantity, not a sum of delays.

Only the Python standard library is used.  Run from the repository root:

    python relay/analog_clock.py --test
    python relay/analog_clock.py --run
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass, replace

# Integration step (s).  Small compared with both the electrical time
# constant L/R and the mechanical period 2*pi*sqrt(m/k).
DT = 1.0e-5

# The discrete clock in clock.py advances one tick at a time; this is the
# nominal length of one such tick, used only to express the analog period in
# tick-equivalents.
NOMINAL_TICK = 1.0e-3


@dataclass(frozen=True)
class Params:
    """Physical parameters of the relay (SI units)."""

    V: float = 12.0        # supply voltage (V)
    L: float = 0.1        # coil inductance (H)
    R: float = 100.0      # coil resistance (ohm)
    m: float = 1.0e-4     # armature mass (kg)
    b: float = 0.05       # damping (N s/m)
    k: float = 100.0      # spring stiffness (N/m)
    c: float = 5.0        # magnetic force coefficient, F = c*i^2 (N/A^2)
    x_open: float = 1.5e-4   # armature travel at which NC opens (m)
    x_close: float = 8.0e-5  # armature travel at which NC closes again (m)
    x0: float = 0.0       # spring rest position (m)


@dataclass
class SimResult:
    transitions: list     # (t, closed_before, closed_after)
    samples: list         # (t, i, x, closed)
    t_end: float
    peak_i: float
    peak_x: float


@dataclass
class Analysis:
    params: Params
    period: float         # s
    period_std: float     # s (population standard deviation)
    duty: float           # fraction of the period the NC contact is closed
    cycles: int
    peak_i: float
    peak_x: float
    t_start: float
    t_end: float


class NoLimitCycle(RuntimeError):
    """Raised when no stable oscillation is found within the time budget."""


def derivative(i, x, v, closed, p):
    """Return (di/dt, dx/dt, dv/dt) for the current contact state.

    Electrical:  contact closed -> L di/dt = V - R i
                 contact open   -> L di/dt = - R i
    Mechanical:  m x'' + b x' + k x = c i^2 - k x0
    """
    if closed:
        di = (p.V - p.R * i) / p.L
    else:
        di = (-p.R * i) / p.L
    dx = v
    dv = (p.c * i * i - p.b * v - p.k * (x - p.x0)) / p.m
    return di, dx, dv


def _frac(x0, x1, threshold):
    """Interpolated crossing fraction of ``threshold`` between x0 and x1."""
    if x1 == x0:
        return 1.0
    f = (threshold - x0) / (x1 - x0)
    if f < 0.0:
        return 0.0
    if f > 1.0:
        return 1.0
    return f


def simulate(p, t_max, dt=DT, sample_dt=None):
    """Integrate the relay model with semi-implicit Euler for ``t_max`` seconds."""
    i = x = v = 0.0
    closed = True
    t = 0.0
    transitions = []
    samples = []
    next_sample = 0.0
    peak_i = peak_x = 0.0

    steps = int(round(t_max / dt))
    for _ in range(steps):
        di, dx, dv = derivative(i, x, v, closed, p)
        i_next = i + di * dt
        v_next = v + dv * dt
        x_next = x + v_next * dt      # semi-implicit: use the new velocity

        was_closed = closed
        t_cross = None
        if closed and x_next >= p.x_open:
            t_cross = t + _frac(x, x_next, p.x_open) * dt
            closed = False
        elif (not closed) and x_next <= p.x_close:
            t_cross = t + _frac(x, x_next, p.x_close) * dt
            closed = True

        i, x, v = i_next, x_next, v_next
        t += dt

        if t_cross is not None:
            transitions.append((t_cross, was_closed, closed))
        peak_i = max(peak_i, abs(i))
        peak_x = max(peak_x, abs(x))

        if sample_dt is not None and t >= next_sample:
            samples.append((t, i, x, closed))
            next_sample += sample_dt

    return SimResult(transitions, samples, t, peak_i, peak_x)


def _check_finite(sim):
    values = [sim.peak_i, sim.peak_x]
    for _, i, x, _ in sim.samples:
        values.extend((i, x))
    for _, f, to in sim.transitions:
        values.extend((f, to))
    for value in values:
        if isinstance(value, float) and not math.isfinite(value):
            return False
    return True


def analyze(p, dt=DT, min_cycles=10, max_time=2.0):
    """Run until at least ``min_cycles`` steady cycles are seen and measure them.

    The first two cycles are discarded as transient, so the statistics come
    from the settled limit cycle.
    """
    t_max = 0.1
    while True:
        sim = simulate(p, t_max, dt)
        rises = [
            t
            for (t, frm, to) in sim.transitions
            if (not frm) and to            # NC contact closes: start of a cycle
        ]
        if len(rises) >= min_cycles + 3 or t_max >= max_time:
            break
        t_max *= 2.0
    else:  # pragma: no cover - the loop always breaks
        raise NoLimitCycle("unreachable")

    if not _check_finite(sim):
        raise NoLimitCycle(f"numerical blow-up: peak_i={sim.peak_i!r} peak_x={sim.peak_x!r}")
    if len(rises) < min_cycles + 3:
        raise NoLimitCycle(
            f"only {max(0, len(rises) - 1)} cycles in {t_max:.2f} s: no stable limit cycle"
        )
    if sim.peak_x > 100 * p.x_open or sim.peak_i > 100 * p.V / p.R:
        raise NoLimitCycle(
            f"trajectory not bounded: peak_i={sim.peak_i:.4g} peak_x={sim.peak_x:.4g}"
        )

    measured = rises[2:]                 # drop the transient
    periods = [b - a for a, b in zip(measured, measured[1:])]
    if len(periods) < min_cycles:
        raise NoLimitCycle(f"only {len(periods)} steady cycles measured")

    mean = sum(periods) / len(periods)
    var = sum((t - mean) ** 2 for t in periods) / len(periods)
    std = math.sqrt(var)

    # Duty cycle: fraction of the measured window the NC contact is closed.
    t_start, t_end = measured[0], measured[-1]
    events = [(t, to) for (t, _, to) in sim.transitions if t >= t_start]
    closed_time = 0.0
    for k in range(len(events) - 1):
        t0, state = events[k]
        t1, _ = events[k + 1]
        a = max(t0, t_start)
        b = min(t1, t_end)
        if b > a and state:
            closed_time += b - a
    duty = closed_time / (t_end - t_start)

    return Analysis(
        params=p,
        period=mean,
        period_std=std,
        duty=duty,
        cycles=len(periods),
        peak_i=sim.peak_i,
        peak_x=sim.peak_x,
        t_start=t_start,
        t_end=t_end,
    )


# ---------------------------------------------------------------------------
# Commands
# ---------------------------------------------------------------------------


def run_test():
    base = Params()
    a = analyze(base)

    rel_std = a.period_std / a.period
    failures = []
    if a.cycles < 10:
        failures.append(f"only {a.cycles} cycles")
    if rel_std >= 0.01:
        failures.append(f"period jitter {rel_std:.3%} >= 1%")
    if not (0.0 < a.duty < 1.0):
        failures.append(f"duty {a.duty} out of range")
    if failures:
        raise NoLimitCycle("; ".join(failures))

    print("Analog relay clock")
    print(f"  parameters: V={base.V} V  L={base.L} H  R={base.R} ohm")
    print(
        f"              m={base.m} kg  b={base.b} N s/m  k={base.k} N/m"
        f"  c={base.c} N/A^2"
    )
    print(f"              x_open={base.x_open} m  x_close={base.x_close} m  dt={DT} s")
    print(f"  measured over {a.cycles} cycles, peak i={a.peak_i:.4g} A, peak x={a.peak_x:.4g} m")
    print(f"  period jitter (std/mean) = {rel_std:.4%}")
    print()

    # Parameter sweeps: the period must clearly follow the physics.
    sweeps = []
    for name, values, key in (
        ("R (ohm)", (50.0, 100.0, 200.0), "R"),
        ("k (N/m)", (50.0, 100.0, 200.0), "k"),
    ):
        print(f"  sweep {name}:")
        periods = []
        ok = True
        for value in values:
            try:
                sa = analyze(replace(base, **{key: value}))
            except NoLimitCycle as exc:
                print(f"    {value:8.1f}  -> no stable limit cycle ({exc})")
                ok = False
                continue
            periods.append(sa.period)
            print(
                f"    {value:8.1f}  -> period {sa.period * 1e3:8.4f} ms"
                f"  duty {sa.duty:.3f}  cycles {sa.cycles}  jitter {sa.period_std / sa.period:.3%}"
            )
        monotone = ok and (
            all(b > a2 for a2, b in zip(periods, periods[1:]))
            or all(b < a2 for a2, b in zip(periods, periods[1:]))
        )
        sweeps.append(monotone)
        print(f"    monotone: {'yes' if monotone else 'no'}")
    print()

    if not any(sweeps):
        raise NoLimitCycle("no sweep was both stable and monotone")

    print("ANALOG CLOCK OK")
    print(f"PERIOD {a.period * 1e3:.4f} ms")
    print(f"DUTY {a.duty:.4f}")
    print(f"CYCLES {a.cycles}")
    print("RELAYS 1")
    # The analog period is a physical time; express it in nominal 1 ms ticks
    # to compare qualitatively with the discrete model (period 5 ticks).
    print(f"EQUIV TICKS {a.period / NOMINAL_TICK:.4f}")
    print("SWEEP OK")
    return 0


def run_table():
    base = Params()
    a = analyze(base)
    print("Analog relay clock: first cycles")
    print(f"  measured period {a.period * 1e3:.4f} ms, duty {a.duty:.4f}")
    print()
    print("   t (ms)    i (mA)    x (um)   contact")
    print("   " + "-" * 38)

    sample_dt = a.period / 16.0
    sim = simulate(base, 3.0 * a.period, sample_dt=sample_dt)
    for t, i, x, closed in sim.samples:
        print(
            f"   {t * 1e3:7.4f}  {i * 1e3:8.4f}  {x * 1e6:8.4f}"
            f"   {'closed' if closed else 'open'}"
        )
    print()
    print(f"  physical period = {a.period * 1e3:.4f} ms"
          f" = {a.period / NOMINAL_TICK:.4f} nominal 1 ms ticks")
    print("  (clock.py's discrete buzzer has a fixed 5-tick period by construction)")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--test", action="store_true", help="verify the limit cycle and sweeps")
    group.add_argument("--run", action="store_true", help="print the first cycles")
    args = parser.parse_args(argv)

    if args.test:
        return run_test()
    return run_table()


if __name__ == "__main__":
    raise SystemExit(main())
