#!/usr/bin/env python3
"""Convergence of the per-step coupled clock with the integration step dt.

``coupled_step_clock.py`` advances the buzzer ODE with semi-implicit Euler at
dt = 1e-5 s and re-solves the machine at every NC crossing.  This module asks
whether the periods it produces depend on dt:

* the same coupled run is done at dt = 1e-5 s and dt = 5e-6 s;
* mean period, every period, the spread (min..max) and the largest per-period
  difference against dt = 1e-5 are compared;
* if the relative difference is above 0.1 %, the integration is refined and the
  comparison is repeated until it is below the tolerance.

Five schemes are available
--------------------------
``euler``
    Exactly ``coupled_step_clock.integrate_coupled`` (semi-implicit Euler,
    crossing fraction interpolated linearly in x, load held over the whole
    step and applied on the *next* step).

``refined``
    The same machine-side coupling (``_phase_w`` / ``_phase_e`` /
    ``energized_load`` are reused unchanged) with three numerical changes:

    1. RK4 instead of semi-implicit Euler for the electrical/mechanical state
       (i, x, v) within each contact state;
    2. the crossing instant is located with a cubic Hermite interpolation of
       x(t) that uses both endpoint positions and velocities, and the state is
       integrated *to* the crossing with RK4;
    3. the load ``n`` (and the contact state) is switched exactly at the
       crossing, and the remainder of the step is integrated in the new state,
       instead of applying the load one step late.

``continuous``
    Exactly ``coupled_continuous.integrate_continuous``: the machine load is
    an RL lag ``tau_m di_m/dt = n V / Rcoil - i_m`` (``V = V0 - Rs (i + i_m)``)
    instead of a step, there is no clock warm-up (clocking starts from the
    machine's reset state), and the state (i, x, v, i_m) is integrated with
    RK4 and exact Hermite crossings.

``coils``
    Exactly ``coupled_coils.integrate_coils``: every energized machine relay
    coil is its own RL element ``L di/dt = V - Rcoil i`` (freewheeling when
    released), grouped into cohorts, with ``V = V0 - Rs (i + sum of energized
    coil currents)`` while the NC contact is closed and ``V = V0 - Rs (sum of
    energized coil currents)`` while it is open (freewheeling currents do not
    load the supply).  No warm-up, RK4 and exact Hermite crossings.

``transitions``
    Exactly ``coupled_transitions.integrate_transitions``: the ``coils``
    model plus cohort armatures ``m x'' + b x' + k x = c_m i^2``.  The coil set
    that loads the supply switches to the solved target only once every
    changing cohort's armature has crossed its contact threshold
    (``tau_settle`` = slowest cohort), instead of instantly at the crossing.
    No warm-up, RK4 and exact Hermite crossings.

Only the Python standard library is used.  Run from the repository root:

    python relay/coupled_convergence.py --test
"""

from __future__ import annotations

import argparse
import math

from analog_clock import DT, Params, _frac, analyze
from coupled_clock import (
    MAX_I,
    MAX_PERIOD_TIME,
    MAX_X,
    NoOscillation,
    RS_DEFAULT,
    Supply,
    loaded_voltage,
)
from coupled_coils import TAU_COIL, integrate_coils
from coupled_continuous import TAU_M, integrate_continuous
from coupled_transitions import integrate_transitions
from coupled_step_clock import (
    WARMUP_OPENINGS,
    _phase_e,
    _phase_w,
    energized_load,
    integrate_coupled,
)
from rom_pc_machine import HLT_ADDR, emulate
from rom_pc_selector import RomPcSelectorMachine

# The two step sizes compared (s).  DT is the value coupled_step_clock uses.
DT_COARSE = DT            # 1e-5
DT_FINE = 5.0e-6
# An extra coarse level, used only to estimate the order of convergence.
DT_ORDER = 2.0e-5

# Relative difference (percent) below which the periods are called independent.
TOLERANCE_PERCENT = 0.1

# Programs compared.  Program 1 is the one shown in coupled_step_clock --test;
# program 2 branches, so it exercises a different phase-load sequence.
PROGRAMS_COMPARED = (1, 2)
# Program used for the per-period table and the order estimate.
TABLE_PROGRAM = 1

EULER = "euler"
REFINED = "refined"
CONTINUOUS = "continuous"
COILS = "coils"
TRANSITIONS = "transitions"


# ---------------------------------------------------------------------------
# Refined per-step integration (RK4 + event sub-stepping)
# ---------------------------------------------------------------------------


def _derivative(i, x, v, closed, n, p, supply):
    """(di/dt, dx/dt, dv/dt) for the current contact state and load."""
    if closed:
        di = (loaded_voltage(i, n, supply) - p.R * i) / p.L
    else:
        di = (-p.R * i) / p.L
    return di, v, (p.c * i * i - p.b * v - p.k * (x - p.x0)) / p.m


def _rk4(i, x, v, closed, n, p, supply, h):
    """One classical RK4 step of (i, x, v) with fixed contact state and load."""
    k1 = _derivative(i, x, v, closed, n, p, supply)
    k2 = _derivative(
        i + 0.5 * h * k1[0],
        x + 0.5 * h * k1[1],
        v + 0.5 * h * k1[2],
        closed, n, p, supply,
    )
    k3 = _derivative(
        i + 0.5 * h * k2[0],
        x + 0.5 * h * k2[1],
        v + 0.5 * h * k2[2],
        closed, n, p, supply,
    )
    k4 = _derivative(
        i + h * k3[0],
        x + h * k3[1],
        v + h * k3[2],
        closed, n, p, supply,
    )
    return (
        i + h / 6.0 * (k1[0] + 2.0 * k2[0] + 2.0 * k3[0] + k4[0]),
        x + h / 6.0 * (k1[1] + 2.0 * k2[1] + 2.0 * k3[1] + k4[1]),
        v + h / 6.0 * (k1[2] + 2.0 * k2[2] + 2.0 * k3[2] + k4[2]),
    )


def _hermite_cross_fraction(x0, v0, x1, v1, h, threshold):
    """Fraction of a step at which x(t) = threshold (cubic Hermite in x).

    ``x(t)`` is interpolated from the endpoint positions and velocities of the
    step (dx/dt = v), then the threshold is bracketed by bisection.  Falls back
    to the linear fraction of ``analog_clock._frac`` if the threshold is not
    bracketed (it always is here, since the endpoints straddle it).
    """
    def value(s):
        h00 = 2.0 * s ** 3 - 3.0 * s ** 2 + 1.0
        h10 = s ** 3 - 2.0 * s ** 2 + s
        h01 = -2.0 * s ** 3 + 3.0 * s ** 2
        h11 = s ** 3 - s ** 2
        return h00 * x0 + h10 * h * v0 + h01 * x1 + h11 * h * v1

    lo, hi = 0.0, 1.0
    f_lo = value(lo) - threshold
    f_hi = value(hi) - threshold
    if f_lo == 0.0:
        return 0.0
    if f_hi == 0.0:
        return 1.0
    if f_lo * f_hi > 0.0:
        return _frac(x0, x1, threshold)
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        f_mid = value(mid) - threshold
        if f_lo * f_mid <= 0.0:
            hi = mid
            f_hi = f_mid
        else:
            lo = mid
            f_lo = f_mid
    return 0.5 * (lo + hi)


def integrate_refined(
    machine, supply=None, params=None, warmup=WARMUP_OPENINGS, dt=DT
):
    """Same coupling as ``integrate_coupled`` with RK4 and exact crossings.

    Returns ``(periods, steps, rows)`` with the same meaning as
    ``coupled_step_clock.integrate_coupled``.
    """
    p = params or Params()
    supply = supply or Supply()

    i = x = v = 0.0
    closed = True
    t = 0.0

    n_idle = energized_load(machine)
    n = n_w = n_e = n_idle

    openings = 0
    t_prev_open = 0.0
    started = warmup <= 0
    start_next = False
    pc = a_w = c_w = None
    if started:
        pc, a_w, c_w = _phase_w(machine)
        n_w = energized_load(machine)
        n = n_w

    periods = []
    steps = []
    rows = []
    out = None

    while True:
        # -- full trial step with the current contact state and load -------
        i1, x1, v1 = _rk4(i, x, v, closed, n, p, supply, dt)

        was_closed = closed
        threshold = None
        if closed and x1 >= p.x_open:
            threshold = p.x_open
            next_closed = False
        elif (not closed) and x1 <= p.x_close:
            threshold = p.x_close
            next_closed = True

        if threshold is None:
            i, x, v = i1, x1, v1
        else:
            # -- event: integrate to the crossing, switch, finish the step --
            f = _hermite_cross_fraction(x, v, x1, v1, dt, threshold)
            f = min(max(f, 0.0), 1.0)
            h1 = f * dt
            i, x, v = _rk4(i, x, v, closed, n, p, supply, h1)
            t_cross = t + h1
            closed = next_closed

            if was_closed and not closed:
                # -- NC opening: phase E of the current machine period ------
                if started:
                    _phase_e(machine, pc, a_w, c_w)
                    n_e = energized_load(machine)
                    periods.append(t_cross - t_prev_open)
                    steps.append((n_w, n_e))

                    a = machine.read_register("A")
                    c = machine.read_register("C")
                    rows.append((pc, a, c))
                    if machine._level(machine.control["OUT"]) == 1:
                        out = a

                openings += 1
                t_prev_open = t_cross

                if started and pc == HLT_ADDR:
                    break
                if not started and openings >= warmup:
                    start_next = True
                if started:
                    n = n_e
            else:
                # -- NC closing: phase W of the next machine period ---------
                if start_next:
                    started = True
                    start_next = False
                if started:
                    pc, a_w, c_w = _phase_w(machine)
                    n_w = energized_load(machine)
                    n = n_w
                else:
                    n = n_idle

            # remainder of the step in the new contact state and load
            i, x, v = _rk4(i, x, v, closed, n, p, supply, dt - h1)

        t += dt

        if not (math.isfinite(i) and math.isfinite(x) and math.isfinite(v)):
            raise NoOscillation(f"numerical blow-up at t={t:.6g} s")
        if abs(i) > MAX_I or abs(x) > MAX_X:
            raise NoOscillation(
                f"trajectory not bounded at t={t:.6g} s: i={i:.4g} A x={x:.4g} m"
            )

        if t - t_prev_open > MAX_PERIOD_TIME:
            raise NoOscillation(
                f"no oscillation at t={t:.6g} s: i={i:.4g} A x={x:.4g} m"
                f" closed={closed}"
            )

    machine.out = out
    machine.periods = len(periods)
    machine.total_time = sum(periods)
    return periods, steps, rows


# ---------------------------------------------------------------------------
# One verified run at a given dt and scheme
# ---------------------------------------------------------------------------


def run_program(program, dt, scheme, supply=None):
    """Run one program coupled at ``dt`` and verify the trace against emulation.

    Returns ``(periods, steps, rows)``.
    """
    supply = supply or Supply()
    machine = RomPcSelectorMachine(program)
    machine.reset()

    if scheme == EULER:
        periods, steps, rows = integrate_coupled(
            machine, supply, None, WARMUP_OPENINGS, dt
        )
    elif scheme == REFINED:
        periods, steps, rows = integrate_refined(
            machine, supply, None, WARMUP_OPENINGS, dt
        )
    elif scheme == CONTINUOUS:
        periods, steps, rows, _loads = integrate_continuous(
            machine, supply, None, dt
        )
    elif scheme == COILS:
        periods, steps, rows, _loads = integrate_coils(
            machine, supply, None, dt
        )
    elif scheme == TRANSITIONS:
        periods, steps, rows, _loads, _phases = integrate_transitions(
            machine, supply, None, dt
        )
    else:  # pragma: no cover - internal
        raise ValueError(f"unknown scheme {scheme!r}")

    expected, expected_out, _expected_carry, _expected_c = emulate(program)
    if rows != expected:
        raise AssertionError(
            f"program {program}: trace at dt={dt:g} ({scheme}) differs:\n"
            f"  relay:  {rows}\n  python: {expected}"
        )
    final_a = machine.read_register("A")
    if machine.out != expected_out or final_a != expected_out:
        raise AssertionError(
            f"program {program}: final A={final_a} OUT={machine.out}, "
            f"want {expected_out}"
        )
    return periods, steps, rows


# ---------------------------------------------------------------------------
# Metrics
# ---------------------------------------------------------------------------


def _mean(values):
    return sum(values) / len(values)


def _spread(values):
    return max(values) - min(values)


def _rms(values):
    return math.sqrt(sum(v * v for v in values) / len(values))


def compare(coarse, fine):
    """Return (max abs diff, relative diff in percent) of two period lists."""
    if len(coarse) != len(fine):
        raise AssertionError(
            f"different period counts: {len(coarse)} vs {len(fine)}"
        )
    diffs = [abs(a - b) for a, b in zip(coarse, fine)]
    max_diff = max(diffs)
    return max_diff, max_diff / _mean(fine) * 100.0


def measured_order(p_coarse, p_mid, p_fine):
    """Estimate the order p from three solutions at dt, dt/2, dt/4.

    With error C*dt^p the successive RMS differences scale as
    (2^p - 1) and (1 - 2^-p), whose ratio is exactly 2^p.
    """
    d1 = _rms([a - b for a, b in zip(p_coarse, p_mid)])
    d2 = _rms([a - b for a, b in zip(p_mid, p_fine)])
    if d1 <= 0.0 or d2 <= 0.0:
        return None
    return math.log2(d1 / d2)


# ---------------------------------------------------------------------------
# Test driver
# ---------------------------------------------------------------------------


def _print_table(program, scheme, coarse, fine, max_diff, rel):
    print(f"PROGRAM {program}  scheme {scheme}")
    print(
        "  dt | mean period (ms) | spread (ms) | "
        "max |diff| vs dt=1e-5 (ms) | rel diff (%)"
    )
    print("  " + "-" * 78)
    print(
        f"  1.0e-05 | {_mean(coarse) * 1e3:16.6f} | {_spread(coarse) * 1e3:11.6f}"
        f" | {0.0:25.3e} | {0.0:12.6f}"
    )
    print(
        f"  5.0e-06 | {_mean(fine) * 1e3:16.6f} | {_spread(fine) * 1e3:11.6f}"
        f" | {max_diff * 1e3:25.3e} | {rel:12.6f}"
    )
    print()


def _print_per_period(coarse, fine, scheme=REFINED):
    print(f"PER-PERIOD PERIODS, program {TABLE_PROGRAM}, scheme {scheme}")
    print("  k   T(dt=1e-5) ms   T(dt=5e-6) ms   diff (us)")
    print("  " + "-" * 48)
    for k, (a, b) in enumerate(zip(coarse, fine)):
        print(f"  {k:2d}  {a * 1e3:14.6f}  {b * 1e3:14.6f}  {(b - a) * 1e6:+.3e}")
    print()


def run_tests():
    supply = Supply(Rs=RS_DEFAULT)
    results = {}

    # -- baseline scheme: exactly coupled_step_clock's integration ----------
    for program in PROGRAMS_COMPARED:
        coarse = run_program(program, DT_COARSE, EULER, supply)[0]
        fine = run_program(program, DT_FINE, EULER, supply)[0]
        max_diff, rel = compare(coarse, fine)
        results[(program, EULER)] = (coarse, fine, max_diff, rel)

    # -- refined scheme -----------------------------------------------------
    for program in PROGRAMS_COMPARED:
        coarse = run_program(program, DT_COARSE, REFINED, supply)[0]
        fine = run_program(program, DT_FINE, REFINED, supply)[0]
        max_diff, rel = compare(coarse, fine)
        results[(program, REFINED)] = (coarse, fine, max_diff, rel)

    # -- continuous-load scheme (no warm-up, RL load lag) -------------------
    for program in PROGRAMS_COMPARED:
        coarse = run_program(program, DT_COARSE, CONTINUOUS, supply)[0]
        fine = run_program(program, DT_FINE, CONTINUOUS, supply)[0]
        max_diff, rel = compare(coarse, fine)
        results[(program, CONTINUOUS)] = (coarse, fine, max_diff, rel)

    # -- per-coil scheme (cohorts, no warm-up) -------------------------------
    for program in PROGRAMS_COMPARED:
        coarse = run_program(program, DT_COARSE, COILS, supply)[0]
        fine = run_program(program, DT_FINE, COILS, supply)[0]
        max_diff, rel = compare(coarse, fine)
        results[(program, COILS)] = (coarse, fine, max_diff, rel)

    # -- continuous-transition scheme (cohort armatures, no warm-up) --------
    for program in PROGRAMS_COMPARED:
        coarse = run_program(program, DT_COARSE, TRANSITIONS, supply)[0]
        fine = run_program(program, DT_FINE, TRANSITIONS, supply)[0]
        max_diff, rel = compare(coarse, fine)
        results[(program, TRANSITIONS)] = (coarse, fine, max_diff, rel)

    # -- order estimates (third level, program 1) ---------------------------
    order_coarse = run_program(TABLE_PROGRAM, DT_ORDER, REFINED, supply)[0]
    order_mid = results[(TABLE_PROGRAM, REFINED)][0]
    order_fine = results[(TABLE_PROGRAM, REFINED)][1]
    order = measured_order(order_coarse, order_mid, order_fine)

    order_cont_coarse = run_program(TABLE_PROGRAM, DT_ORDER, CONTINUOUS, supply)[0]
    order_cont_mid = results[(TABLE_PROGRAM, CONTINUOUS)][0]
    order_cont_fine = results[(TABLE_PROGRAM, CONTINUOUS)][1]
    order_cont = measured_order(order_cont_coarse, order_cont_mid, order_cont_fine)

    order_coil_coarse = run_program(TABLE_PROGRAM, DT_ORDER, COILS, supply)[0]
    order_coil_mid = results[(TABLE_PROGRAM, COILS)][0]
    order_coil_fine = results[(TABLE_PROGRAM, COILS)][1]
    order_coil = measured_order(order_coil_coarse, order_coil_mid, order_coil_fine)

    order_trans_coarse = run_program(TABLE_PROGRAM, DT_ORDER, TRANSITIONS, supply)[0]
    order_trans_mid = results[(TABLE_PROGRAM, TRANSITIONS)][0]
    order_trans_fine = results[(TABLE_PROGRAM, TRANSITIONS)][1]
    order_trans = measured_order(order_trans_coarse, order_trans_mid, order_trans_fine)

    # -- Rs = 0 control: no load reaches the buzzer, the period must be flat -
    control = {}
    for dt in (DT_COARSE, DT_FINE):
        periods = run_program(TABLE_PROGRAM, dt, REFINED, Supply(Rs=0.0))[0]
        control[dt] = (periods, analyze(Params(), dt=dt).period)

    # -- report ------------------------------------------------------------
    print("COUPLED PER-STEP CONVERGENCE")
    print(f"Rcoil={supply.Rcoil:.0f} ohm  Rs={supply.Rs:.1f} ohm"
          f"  warmup={WARMUP_OPENINGS} openings (euler/refined)")
    print(f"continuous scheme: no warm-up, tau_m=L/Rcoil={TAU_M * 1e6:.2f} us")
    print(f"per-coil scheme: no warm-up, tau_coil=L/Rcoil={TAU_COIL * 1e6:.2f} us")
    print("transitions scheme: no warm-up, cohort armatures m x''+b x'+k x=c_m i^2")
    print()

    for scheme in (EULER, REFINED, CONTINUOUS, COILS, TRANSITIONS):
        for program in PROGRAMS_COMPARED:
            coarse, fine, max_diff, rel = results[(program, scheme)]
            _print_table(program, scheme, coarse, fine, max_diff, rel)

    _print_per_period(*results[(TABLE_PROGRAM, REFINED)][:2])
    _print_per_period(*results[(TABLE_PROGRAM, CONTINUOUS)][:2], scheme=CONTINUOUS)
    _print_per_period(*results[(TABLE_PROGRAM, COILS)][:2], scheme=COILS)
    _print_per_period(*results[(TABLE_PROGRAM, TRANSITIONS)][:2], scheme=TRANSITIONS)

    # -- trace verification is inside run_program; say so -------------------
    for program in PROGRAMS_COMPARED:
        print(f"TRACE PROGRAM {program} MATCH (both dt, all schemes)")

    # -- Rs = 0 control -----------------------------------------------------
    print()
    print("Rs=0 CONTROL (program 1, refined): no load reaches the buzzer")
    for dt, (periods, baseline) in control.items():
        mean = _mean(periods)
        delta = (mean - baseline) / baseline * 100.0
        print(
            f"  dt={dt:.1e}  period {mean * 1e3:9.6f} ms"
            f"  spread {_spread(periods) * 1e3:.3e} ms"
            f"  [Euler analyze {baseline * 1e3:9.6f} ms, delta {delta:+.5f} %]"
        )
    control_means = [_mean(control[dt][0]) for dt in (DT_COARSE, DT_FINE)]
    control_rel = abs(control_means[1] - control_means[0]) / control_means[0] * 100.0
    print(f"  dt=5e-6 vs dt=1e-5: {control_rel:.5f} percent")
    print("  (analog_clock.analyze is semi-implicit Euler; its period carries a")
    print("   first-order bias, so only flatness and the dt difference are checked)")
    for dt, (periods, _baseline) in control.items():
        if _spread(periods) > 1e-4 * _mean(periods):
            raise AssertionError(f"Rs=0 control varies at dt={dt:g}")
    if control_rel > TOLERANCE_PERCENT:
        raise AssertionError(f"Rs=0 control depends on dt: {control_rel:.4f} percent")
    print("RS=0 FLAT")

    # -- verdict -----------------------------------------------------------
    print()
    failing = [
        (program, scheme, rel)
        for program in PROGRAMS_COMPARED
        for scheme in (REFINED, CONTINUOUS, COILS, TRANSITIONS)
        for rel in [results[(program, scheme)][3]]
        if rel > TOLERANCE_PERCENT
    ]
    max_rel_refined = max(results[(program, REFINED)][3]
                          for program in PROGRAMS_COMPARED)
    max_rel_continuous = max(results[(program, CONTINUOUS)][3]
                             for program in PROGRAMS_COMPARED)
    max_rel_coils = max(results[(program, COILS)][3]
                        for program in PROGRAMS_COMPARED)
    max_rel_transitions = max(results[(program, TRANSITIONS)][3]
                              for program in PROGRAMS_COMPARED)
    print(f"REFINED max relative difference: {max_rel_refined:.6f} percent"
          f"  (tolerance {TOLERANCE_PERCENT:.1f} percent)")
    print(f"CONTINUOUS max relative difference: {max_rel_continuous:.6f} percent"
          f"  (tolerance {TOLERANCE_PERCENT:.1f} percent)")
    print(f"COILS max relative difference: {max_rel_coils:.6f} percent"
          f"  (tolerance {TOLERANCE_PERCENT:.1f} percent)")
    print(f"TRANSITIONS max relative difference: {max_rel_transitions:.6f} percent"
          f"  (tolerance {TOLERANCE_PERCENT:.1f} percent)")
    if order is None:
        print("ORDER p (refined) = not measurable (difference at rounding level)")
    else:
        print(f"ORDER p (refined) = {order:.2f} (from dt={DT_ORDER:.0e}, "
              f"{DT_COARSE:.0e}, {DT_FINE:.0e})")
    if order_cont is None:
        print("ORDER p (continuous) = not measurable (difference at rounding level)")
    else:
        print(f"ORDER p (continuous) = {order_cont:.2f} (from dt={DT_ORDER:.0e}, "
              f"{DT_COARSE:.0e}, {DT_FINE:.0e})")
    if order_coil is None:
        print("ORDER p (coils) = not measurable (difference at rounding level)")
    else:
        print(f"ORDER p (coils) = {order_coil:.2f} (from dt={DT_ORDER:.0e}, "
              f"{DT_COARSE:.0e}, {DT_FINE:.0e})")
    if order_trans is None:
        print("ORDER p (transitions) = not measurable (difference at rounding level)")
    else:
        print(f"ORDER p (transitions) = {order_trans:.2f} (from dt={DT_ORDER:.0e}, "
              f"{DT_COARSE:.0e}, {DT_FINE:.0e})")

    if failing:
        print("CONVERGENCE NOT OK")
        print("NOT DT INDEPENDENT")
        return 1
    print("CONVERGENCE OK")
    print("DT INDEPENDENT")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument(
        "--test", action="store_true", help="compare dt=1e-5 and dt=5e-6"
    )
    args = parser.parse_args(argv)

    if args.test:
        return run_tests()
    return 2  # pragma: no cover - argparse requires one option


if __name__ == "__main__":
    raise SystemExit(main())
