#!/usr/bin/env python3
"""Continuous-load coupled relay clock: the machine load is an RL lag.

``coupled_step_clock.py`` re-solves the machine at every NC crossing and feeds
the energized-coil count ``n`` back into the buzzer supply as a *step*: between
two crossings the load is held constant, so the supply voltage jumps only when
the machine changes state.  A real relay coil is an inductor, so its current
cannot jump; this module removes that simplification.

Model
-----
The buzzer is the physical relay of ``analog_clock.Params``; the machine draws
an aggregate load current ``i_m`` from the same supply::

    shared supply:   V  = V0 - Rs * (i + i_m)
    buzzer coil:     NC closed:  L di/dt = V - R i
                     NC open:    L di/dt = - R i
    armature:        m x'' + b x' + k x = c i^2
    machine load:    tau_m di_m/dt = n * V / Rcoil - i_m

``n`` is the instantaneous number of energized machine relay coils (the
``RC.buzz.K`` buzzer coil excluded, exactly as ``energized_load`` counts it).
``i_m`` is a first-order lag towards the current the load would draw at the
present terminal voltage, so the supply voltage and the load current vary at
*every* integration step, not only at a crossing.

Why ``tau_m = L_coil / R_coil``
------------------------------
A relay coil is an RL circuit: its current obeys ``L di/dt = V - R i``, whose
solution is an exponential approach to ``V/R`` with time constant ``L/R``.  The
aggregate machine load is the same kind of coil, so its lag is
``tau_m = L_coil / Rcoil``.  The machine relays are the same relay type as the
buzzer, so ``L_coil = Params().L = 0.1 H``; with ``Rcoil = 1500 ohm`` this gives
``tau_m = 6.667e-5 s`` (66.7 us).  That is short compared with a period
(~5.3 ms) but long compared with the integration step, so the lag is resolved
and matters only for a few hundred microseconds after each state change.

No warm-up
----------
The machine starts in its **reset state** (every memory relay released, NC
contact closed, ``i = x = v = i_m = 0``) and is clocked from the first NC
crossing on.  No warm-up openings are run and none are discarded: the reported
periods include the buzzer's pull-in transient.  The machine sequence does not
depend on the period lengths, so the trace is still exactly the emulated one.

Integration
-----------
RK4 on the state ``(i, x, v, i_m)`` with the contact state and ``n`` held over
a segment, and the crossing located with a cubic Hermite interpolation of
``x(t)`` (the same event scheme as ``coupled_convergence.integrate_refined``);
after the crossing the remainder of the step is integrated in the new contact
state and with the new load.

Remaining simplifications (honest list)
---------------------------------------
* ``n`` is still piecewise constant between crossings -- the machine is only
  solved at the NC crossings, so its relay state cannot change in between.
  What is now continuous is the *load current* ``i_m``, not ``n``.
* The buzzer current is included in the supply drop in both contact states
  (formula above).  Physically, while the NC contact is open the buzzer coil
  freewheels through its own resistance and does not load the supply; this
  model keeps the single stated ``V = V0 - Rs (i + i_m)`` for simplicity.
* The machine is still a logical relay network solved at each crossing; no
  coil-level dynamics are modelled on the machine side beyond the aggregate
  ``i_m``.
* Contact hysteresis and the armature model are unchanged from
  ``analog_clock.py``.

Only the Python standard library is used.  Run from the repository root:

    python relay/coupled_continuous.py --test
    python relay/coupled_continuous.py --run 1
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
    RCOIL,
    RS_DEFAULT,
    Supply,
)
from coupled_step_clock import _phase_e, _phase_w, energized_load
from machine import _bit
from rom_pc_machine import HLT_ADDR, PROGRAMS, _inject_seed, emulate
from rom_pc_selector import BOOT_NODES, RomPcSelectorMachine, check_bank

# Aggregate machine-load time constant (s): a relay coil is an RL circuit with
# tau = L/R.  The machine relays are the same coil type as the buzzer, so
# L_coil = Params().L and R_coil = RCOIL.
TAU_M = Params().L / RCOIL

# Periods shown in the per-step table of --test.
TABLE_ROWS = 8


# ---------------------------------------------------------------------------
# Continuous-load integration (RK4 + exact crossing)
# ---------------------------------------------------------------------------


def _derivative(i, x, v, i_m, closed, n, p, supply, tau_m):
    """(di/dt, dx/dt, dv/dt, di_m/dt) for the current state and load."""
    voltage = supply.V0 - supply.Rs * (i + i_m)
    if closed:
        di = (voltage - p.R * i) / p.L
    else:
        di = (-p.R * i) / p.L
    di_m = (n * voltage / supply.Rcoil - i_m) / tau_m
    return di, v, (p.c * i * i - p.b * v - p.k * (x - p.x0)) / p.m, di_m


def _rk4(i, x, v, i_m, closed, n, p, supply, tau_m, h):
    """One classical RK4 step of (i, x, v, i_m) with fixed contact and load."""
    k1 = _derivative(i, x, v, i_m, closed, n, p, supply, tau_m)
    k2 = _derivative(
        i + 0.5 * h * k1[0],
        x + 0.5 * h * k1[1],
        v + 0.5 * h * k1[2],
        i_m + 0.5 * h * k1[3],
        closed, n, p, supply, tau_m,
    )
    k3 = _derivative(
        i + 0.5 * h * k2[0],
        x + 0.5 * h * k2[1],
        v + 0.5 * h * k2[2],
        i_m + 0.5 * h * k2[3],
        closed, n, p, supply, tau_m,
    )
    k4 = _derivative(
        i + h * k3[0],
        x + h * k3[1],
        v + h * k3[2],
        i_m + h * k3[3],
        closed, n, p, supply, tau_m,
    )
    return (
        i + h / 6.0 * (k1[0] + 2.0 * k2[0] + 2.0 * k3[0] + k4[0]),
        x + h / 6.0 * (k1[1] + 2.0 * k2[1] + 2.0 * k3[1] + k4[1]),
        v + h / 6.0 * (k1[2] + 2.0 * k2[2] + 2.0 * k3[2] + k4[2]),
        i_m + h / 6.0 * (k1[3] + 2.0 * k2[3] + 2.0 * k3[3] + k4[3]),
    )


def _hermite_cross_fraction(x0, v0, x1, v1, h, threshold):
    """Fraction of a step at which x(t) = threshold (cubic Hermite in x).

    ``x(t)`` is interpolated from the endpoint positions and velocities of the
    step (dx/dt = v), then the threshold is bracketed by bisection.  Falls back
    to the linear fraction of ``analog_clock._frac`` if the threshold is not
    bracketed.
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


def integrate_continuous(machine, supply=None, params=None, dt=DT, tau_m=TAU_M):
    """Integrate the buzzer with the machine load as a continuous RL lag.

    ``machine`` must already be reset (no seed).  No warm-up: the machine is
    clocked from the first crossing.  Returns ``(periods, steps, rows, loads)``:

    periods[k]  duration of machine period k (opening to opening, s)
    steps[k]    ``(n_W, n_E)`` -- the machine load in the closed/open half
    rows[k]     ``(PC, A, C)`` committed at the end of machine period k
    loads[k]    ``(n_W, n_E, i_m_start, i_m_max, i_m_end)`` -- the load current
                at the start, the maximum inside, and the end of period k
    """
    p = params or Params()
    supply = supply or Supply()

    i = x = v = i_m = 0.0
    closed = True
    t = 0.0

    # No warm-up: phase W of the first instruction runs now, from reset.
    pc, a_w, c_w = _phase_w(machine)
    n_w = energized_load(machine)
    n = n_w

    t_prev_open = 0.0
    im_prev_open = 0.0
    im_max = 0.0

    periods = []
    steps = []
    rows = []
    loads = []
    out = None

    while True:
        i1, x1, v1, im1 = _rk4(i, x, v, i_m, closed, n, p, supply, tau_m, dt)

        threshold = None
        if closed and x1 >= p.x_open:
            threshold = p.x_open
            next_closed = False
        elif (not closed) and x1 <= p.x_close:
            threshold = p.x_close
            next_closed = True

        if threshold is None:
            i, x, v, i_m = i1, x1, v1, im1
        else:
            # -- event: integrate to the crossing, switch, finish the step --
            f = _hermite_cross_fraction(x, v, x1, v1, dt, threshold)
            f = min(max(f, 0.0), 1.0)
            h1 = f * dt
            i, x, v, i_m = _rk4(i, x, v, i_m, closed, n, p, supply, tau_m, h1)
            t_cross = t + h1
            was_closed = closed
            closed = next_closed

            if was_closed and not closed:
                # -- NC opening: phase E of the current machine period ------
                _phase_e(machine, pc, a_w, c_w)
                n_e = energized_load(machine)
                im_max = max(im_max, abs(i_m))
                periods.append(t_cross - t_prev_open)
                steps.append((n_w, n_e))
                loads.append((n_w, n_e, im_prev_open, im_max, i_m))

                a = machine.read_register("A")
                c = machine.read_register("C")
                rows.append((pc, a, c))
                if machine._level(machine.control["OUT"]) == 1:
                    out = a

                t_prev_open = t_cross
                im_prev_open = i_m
                im_max = abs(i_m)
                if pc == HLT_ADDR:
                    break
                n = n_e
            else:
                # -- NC closing: phase W of the next machine period ---------
                pc, a_w, c_w = _phase_w(machine)
                n_w = energized_load(machine)
                n = n_w

            # remainder of the step in the new contact state and load
            i, x, v, i_m = _rk4(
                i, x, v, i_m, closed, n, p, supply, tau_m, dt - h1
            )

        t += dt
        im_max = max(im_max, abs(i_m))

        if not (
            math.isfinite(i)
            and math.isfinite(x)
            and math.isfinite(v)
            and math.isfinite(i_m)
        ):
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
    return periods, steps, rows, loads


# ---------------------------------------------------------------------------
# One full verified program
# ---------------------------------------------------------------------------


def run_continuous(program, supply=None, params=None, dt=DT):
    """Build, reset (no seed, no warm-up), run and verify one program.

    Returns ``(machine, periods, steps, rows, loads)``.
    """
    machine = RomPcSelectorMachine(program)
    if machine.circuit.drivers:
        raise AssertionError(
            f"construction already drives nodes: {sorted(machine.circuit.drivers)}"
        )
    if machine.result is not None:
        raise AssertionError("construction already solved/seeded the circuit")

    machine.reset()  # no seed and no bank load

    if set(machine.circuit.drivers) != set(BOOT_NODES):
        raise AssertionError(
            f"drivers {sorted(machine.circuit.drivers)}, want only {list(BOOT_NODES)}"
        )
    if machine.step_node in machine.circuit.drivers:
        raise AssertionError("the clock node is driven from Python")

    # No warm-up: clocking starts from the machine's reset state.
    if (
        machine.read_pc() != 0
        or machine.read_register("A") != 0
        or machine.read_register("C") != 0
    ):
        raise AssertionError("machine is not in its reset state at clock start")

    periods, steps, rows, loads = integrate_continuous(
        machine, supply, params, dt
    )

    expected, expected_out, expected_carry, expected_c = emulate(program)
    if rows != expected:
        raise AssertionError(
            f"program {program} trace differs:\n"
            f"  relay:  {rows}\n  python: {expected}"
        )
    final_a = machine.read_register("A")
    if machine.out != expected_out or final_a != expected_out:
        raise AssertionError(
            f"program {program}: final A={final_a} OUT={machine.out}, "
            f"want {expected_out}"
        )
    spec = PROGRAMS[program]
    if spec.get("branch_on_carry"):
        final_carry = _bit(machine.result, machine.carry_q)
        if final_carry != expected_carry:
            raise AssertionError(
                f"program {program}: final carry={final_carry}, "
                f"want {expected_carry}"
            )
        if machine.read_register("C") != expected_c:
            raise AssertionError(
                f"program {program}: final C={machine.read_register('C')}, "
                f"want {expected_c}"
            )

    for name in ("A", "C"):
        d_nodes, load, _q = machine.regs[name]
        if set(d_nodes) & set(machine.circuit.drivers) or load in machine.circuit.drivers:
            raise AssertionError(
                f"program {program}: register {name} steered from Python"
            )
    check_bank(machine)
    return machine, periods, steps, rows, loads


# ---------------------------------------------------------------------------
# Reporting
# ---------------------------------------------------------------------------


def _mean(values):
    return sum(values) / len(values)


def run_tests():
    baseline = analyze(Params()).period
    supply = Supply(Rs=RS_DEFAULT)

    results = {}
    for program in PROGRAMS:
        results[program] = run_continuous(program, supply)

    # Reset from arbitrary injected latch states returns to PC=0, A=C=0.
    probe = RomPcSelectorMachine(1)
    checked = 0
    for value in (1, 7, 42, 1234, 99991, 305419896, 271828182, 161803398):
        probe.assert_reset(_inject_seed(probe, value))
        checked += 1
    if checked != 8:
        raise AssertionError(f"checked {checked} injected states, want 8")

    # The load really changes between phases, and the lag current really moves.
    all_steps = [pair for _, _, steps, _, _ in results.values() for pair in steps]
    n_values = {n for pair in all_steps for n in pair}
    if len(n_values) < 2:
        raise AssertionError(f"the machine load never changed: n={n_values}")

    table_program = 1
    table = results[table_program]
    table_periods = table[1]
    table_loads = table[4]
    im_max_values = [row[3] for row in table_loads]
    if max(im_max_values) - min(im_max_values) <= 0.0:
        raise AssertionError("the load current i_m never varied")
    if max(table_periods) - min(table_periods) <= 0.0:
        raise AssertionError(
            f"program {table_program}: the period did not vary step to step"
        )

    print("CONTINUOUS COUPLING OK")
    for program in PROGRAMS:
        print(f"PROGRAM {program} MATCH")
    print("NO SEEDS")
    print("NO WARMUP")
    print("RESET OK")
    print("DIRECT DATAPATH")

    for program in PROGRAMS:
        periods = results[program][1]
        print(f"PERIOD PROGRAM {program} {_mean(periods) * 1e3:.4f} ms")
    print(f"BASELINE {baseline * 1e3:.4f} ms")

    total_time = sum(sum(r[1]) for r in results.values())
    total_periods = sum(len(r[1]) for r in results.values())
    aggregate = total_time / total_periods
    delta = (aggregate - baseline) / baseline * 100.0
    print(f"DELTA {delta:+.4f} percent")

    # -- per-step table ------------------------------------------------------
    start = min(2, max(0, len(table_periods) - TABLE_ROWS))
    shown = min(TABLE_ROWS, len(table_periods) - start)
    print()
    print(
        f"Per-step continuous load, program {table_program} "
        f"(Rcoil={RCOIL:.0f} ohm, Rs={RS_DEFAULT:.1f} ohm, "
        f"tau_m={TAU_M * 1e6:.2f} us):"
    )
    print(
        "  period   n at W   n at E   i_m start   i_m max   i_m end"
        "   period (ms)"
    )
    print("  " + "-" * 72)
    for k in range(start, start + shown):
        n_w, n_e, im0, immax, im1 = table_loads[k]
        print(
            f"  {k:6d}   {n_w:6d}   {n_e:6d}"
            f"   {im0 * 1e3:8.3f}   {immax * 1e3:7.3f}   {im1 * 1e3:7.3f}"
            f"   {table_periods[k] * 1e3:10.5f}"
        )
    print(
        f"  i_m in mA; spread over {len(table_periods)} periods:"
        f" {min(table_periods) * 1e3:.5f} .. {max(table_periods) * 1e3:.5f} ms"
    )
    return 0


def run_demo(program):
    machine, periods, steps, rows, loads = run_continuous(program, Supply())
    t = 0.0
    for k, ((pc, a, c), (n_w, n_e), (_, _, im0, immax, im1), period) in enumerate(
        zip(rows, steps, loads, periods)
    ):
        print(
            f"p{k:02d} t={t * 1e3:9.4f} ms  PC={pc}  A={a:2d}  C={c:2d}"
            f"  nW={n_w:3d}  nE={n_e:3d}  i_m={im1 * 1e3:7.3f} mA"
            f"  T={period * 1e3:8.4f} ms"
        )
        t += period
    print(
        f"mean period {_mean(periods) * 1e3:.4f} ms"
        f"  total {sum(periods) * 1e3:.4f} ms"
    )
    spec = PROGRAMS[program]
    if spec.get("branch_on_carry"):
        carry = _bit(machine.result, machine.carry_q)
        c = machine.read_register("C")
        print(
            f"{spec['name']} {spec['result']} = {machine.out}"
            f" (carry={carry}, C={c})"
        )
    else:
        print(f"{spec['name']} {spec['result']} = {machine.out}")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--test", action="store_true", help="run all five programs")
    group.add_argument(
        "--run", type=int, choices=tuple(PROGRAMS), help="trace one program"
    )
    args = parser.parse_args(argv)

    if args.test:
        return run_tests()
    return run_demo(args.run)


if __name__ == "__main__":
    raise SystemExit(main())
