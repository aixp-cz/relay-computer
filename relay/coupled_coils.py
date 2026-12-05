#!/usr/bin/env python3
"""Per-relay coil coupling: every machine relay coil is its own RL element.

``coupled_continuous.py`` replaces the machine load by one aggregate current
``i_m`` that lags towards ``n V / Rcoil``.  That is already a continuous load,
but it is a single state: the machine side is still a logical relay network
whose coils are counted, not modelled.  Here every energized machine relay
coil is an RL element with the same ``L`` and ``Rcoil`` as the buzzer coil,
and the coils are grouped into *cohorts* so the cost stays small.

Model
-----
Shared supply, source ``V0`` behind the series resistance ``Rs``.  Only the
coils that are connected to the supply load it; a freewheeling coil circulates
its current through its own resistance and is *not* part of the supply drop::

    V = V0 - Rs * (sum of energized coil currents)      NC open
    V = V0 - Rs * (i_buzzer + sum of energized coils)   NC closed

    buzzer coil:   NC closed:  L di/dt = V - R i
                   NC open:    L di/dt = - R i          (freewheels, not in V)
    machine coil:  energized:  L di/dt = V - Rcoil i
                   released:   L di/dt = - Rcoil i      (freewheels, not in V)
    armature:      m x'' + b x' + k x = c i^2

This is the physical choice: a released relay coil (and the buzzer coil while
the NC contact is open) keeps evolving its current but draws no supply current,
so it cannot lower the terminal voltage.  Previously every coil current was
added to the supply drop, which let freewheeling currents load the supply.

A cohort is a group of coils that share the same current history: they were
switched on at the same crossing (all start at ``0``) or switched off at the
same crossing (all freewheel from the same current).  Each cohort carries a
count and one current; the current of a cohort with ``k`` coils contributes
``k * i`` to the supply load.  Only the Python standard library is used.

Why cohorts are exact
---------------------
All coils are identical (same ``L``, same ``Rcoil``) and every energized coil
sees the same terminal voltage ``V``.  Their ODEs are therefore identical, so
coils with the same current stay identical for ever and can be represented by
one state.  Two reductions are used:

* **Freewheeling coils.**  A released coil obeys ``L di/dt = -Rcoil i``, which
  does not depend on ``V`` and is linear.  The sum of any number of such
  currents obeys the same equation, so all freewheeling currents are merged
  into a single decaying state.  This is exact for the sum; since freewheeling
  currents do not enter the supply drop, the merge has no effect on ``V`` at
  all (it is kept only to report the total coil current).
* **Energized cohorts.**  Energized cohorts share the same ODE, so their
  currents converge exponentially (time constant ``L/Rcoil``).  Cohorts whose
  currents differ by less than ``MERGE_EPS`` are merged (total current is
  preserved exactly: the merged current is the count-weighted mean).  The
  merge error per switched-off coil is at most ``MERGE_EPS`` ampere.

Switching policy (documented)
-----------------------------
A relay that de-energizes keeps its own current and freewheels; a relay that
re-energizes starts from ``0`` (its freewheeling current is not handed back).
This is the policy of the cohort representation and of the brute-force
per-coil check, so the two agree by construction.  Discarding the residual
current of a coil that is switched on again is the one physical
simplification of the coil model; it matters only if a relay re-closes within
a few ``L/Rcoil`` (~67 us) of releasing.

Integration
-----------
RK4 on ``(i, x, v, cohort currents..., freewheeling current)`` with the
contact state and the coil set held over a segment, and the crossing located
with the same cubic Hermite interpolation of ``x(t)`` as
``coupled_continuous.integrate_continuous``.  After the crossing the rest of
the step is integrated with the new contact state and the new coil set.

Only the Python standard library is used.  Run from the repository root:

    python relay/coupled_coils.py --test
    python relay/coupled_coils.py --run 1
"""

from __future__ import annotations

import argparse
import math

from analog_clock import DT, Params, analyze
from coupled_clock import (
    MAX_I,
    MAX_PERIOD_TIME,
    MAX_X,
    NoOscillation,
    RCOIL,
    RS_DEFAULT,
    Supply,
)
from coupled_continuous import _hermite_cross_fraction
from coupled_step_clock import _phase_e, _phase_w
from machine import _bit
from rom_pc_machine import HLT_ADDR, PROGRAMS, _inject_seed, emulate
from rom_pc_selector import BOOT_NODES, RomPcSelectorMachine, check_bank

# Time constant of one relay coil (s): tau = L / Rcoil.
TAU_COIL = Params().L / RCOIL
# Energized cohorts closer than this (A) are merged; see the module docstring.
MERGE_EPS = 1.0e-12
# Freewheeling currents below this (A) are flushed to zero.
DECAY_FLOOR = 1.0e-18
# Periods shown in the per-period table of --test.
TABLE_ROWS = 8


def energized_names(machine):
    """Set of energized relay coil names, excluding the buzzer coil.

    ``RC.buzz.K`` is the buzzer itself (its current is ``i`` in the ODE), so it
    is not a machine load, exactly as ``coupled_step_clock.energized_load``.
    """
    return {
        name
        for name, value in machine.result.states.items()
        if value and name != "RC.buzz.K"
    }


# ---------------------------------------------------------------------------
# Cohort bookkeeping
# ---------------------------------------------------------------------------


class CoilModel:
    """Energized cohorts plus the freewheeling current of released coils.

    ``merge=True`` is the compact cohort model; ``merge=False`` is the
    brute-force per-coil model used only for the one-period verification
    (every energized coil is its own cohort and every freewheeling current is
    kept separately).
    """

    def __init__(self, merge=True):
        self.merge = merge
        self.cohorts = []    # [count, current, {names}]
        self.decaying = []   # freewheeling currents (one aggregate if merge)
        self.by_name = {}    # energized name -> cohort

    # -- flat state ---------------------------------------------------------

    def counts(self):
        return [c[0] for c in self.cohorts]

    def flat(self, base):
        return (
            list(base)
            + [c[1] for c in self.cohorts]
            + list(self.decaying)
        )

    def load(self, state):
        n = len(self.cohorts)
        for j, cohort in enumerate(self.cohorts):
            cohort[1] = state[3 + j]
        self.decaying = list(state[3 + n:])
        if self.merge:
            if not self.decaying:
                self.decaying = [0.0]
            elif abs(self.decaying[0]) < DECAY_FLOOR:
                self.decaying = [0.0]

    def total(self):
        return (
            sum(c[0] * c[1] for c in self.cohorts)
            + sum(self.decaying)
        )

    # -- switching ----------------------------------------------------------

    def switch(self, names):
        """Move to the energized set ``names`` at a crossing."""
        names = set(names)
        old = set(self.by_name)
        off = old - names
        on = names - old

        off_values = []
        for name in off:
            cohort = self.by_name.pop(name)
            off_values.append(cohort[1])
            cohort[0] -= 1
            cohort[2].discard(name)
        self.cohorts = [c for c in self.cohorts if c[0] > 0]

        if self.merge:
            self.decaying = [sum(self.decaying) + sum(off_values)]
        else:
            self.decaying.extend(off_values)

        if on:
            if self.merge:
                groups = [on]
            else:
                groups = [{name} for name in on]
            for group in groups:
                cohort = [len(group), 0.0, set(group)]
                self.cohorts.append(cohort)
                for name in group:
                    self.by_name[name] = cohort

        if self.merge:
            self._merge_cohorts()

    def _merge_cohorts(self):
        changed = True
        while changed:
            changed = False
            for a in range(len(self.cohorts)):
                first = self.cohorts[a]
                for b in range(a + 1, len(self.cohorts)):
                    second = self.cohorts[b]
                    if abs(first[1] - second[1]) <= MERGE_EPS:
                        ca, cb = first[0], second[0]
                        first[1] = (ca * first[1] + cb * second[1]) / (ca + cb)
                        first[0] = ca + cb
                        first[2] |= second[2]
                        for name in second[2]:
                            self.by_name[name] = first
                        del self.cohorts[b]
                        changed = True
                        break
                if changed:
                    break


# ---------------------------------------------------------------------------
# RK4 on the flattened coil state
# ---------------------------------------------------------------------------


def _derivative(state, counts, closed, p, supply):
    """d/dt of (i, x, v, cohort currents..., freewheeling current).

    The supply drop only counts the coils connected to the supply: the buzzer
    coil while the NC contact is closed, plus the energized machine coils.
    Freewheeling currents (buzzer while open, released machine coils) still
    decay but do not load the supply.
    """
    i, x, v = state[0], state[1], state[2]
    n_on = len(counts)
    on_current = sum(
        counts[j] * state[3 + j] for j in range(n_on)
    )
    load = on_current + (i if closed else 0.0)
    voltage = supply.V0 - supply.Rs * load

    if closed:
        di = (voltage - p.R * i) / p.L
    else:
        di = (-p.R * i) / p.L
    out = [di, v, (p.c * i * i - p.b * v - p.k * (x - p.x0)) / p.m]
    for j in range(n_on):
        out.append((voltage - supply.Rcoil * state[3 + j]) / p.L)
    out.extend(-supply.Rcoil * current / p.L for current in state[3 + n_on:])
    return out


def _rk4(state, counts, closed, p, supply, h):
    """One classical RK4 step with a fixed contact state and coil set."""
    k1 = _derivative(state, counts, closed, p, supply)
    s2 = [a + 0.5 * h * b for a, b in zip(state, k1)]
    k2 = _derivative(s2, counts, closed, p, supply)
    s3 = [a + 0.5 * h * b for a, b in zip(state, k2)]
    k3 = _derivative(s3, counts, closed, p, supply)
    s4 = [a + h * b for a, b in zip(state, k3)]
    k4 = _derivative(s4, counts, closed, p, supply)
    return [
        a + h / 6.0 * (b1 + 2.0 * b2 + 2.0 * b3 + b4)
        for a, b1, b2, b3, b4 in zip(state, k1, k2, k3, k4)
    ]


# ---------------------------------------------------------------------------
# The coupled integration
# ---------------------------------------------------------------------------


def integrate_coils(
    machine,
    supply=None,
    params=None,
    dt=DT,
    merge=True,
    max_periods=None,
):
    """Integrate the buzzer and the per-coil machine load together.

    ``machine`` must already be reset (no seed).  No warm-up: the machine is
    clocked from the first crossing.  Returns ``(periods, steps, rows, loads)``:

    periods[k]  duration of machine period k (opening to opening, s)
    steps[k]    ``(n_W, n_E)`` energized machine coils in each half
    rows[k]     ``(PC, A, C)`` committed at the end of period k
    loads[k]    ``(n_W, n_E, max_cohorts, I_start, I_max, I_end)`` total machine
                coil current (A), including freewheeling coils

    With ``max_periods`` set the run stops after that many periods.
    """
    p = params or Params()
    supply = supply or Supply()

    i = x = v = 0.0
    closed = True
    t = 0.0

    model = CoilModel(merge=merge)
    pc, a_w, c_w = _phase_w(machine)
    names = energized_names(machine)
    model.switch(names)
    n_w = len(names)
    n = n_w

    t_prev_open = 0.0
    current_prev_open = 0.0
    current_max = 0.0
    cohort_max = len(model.cohorts)

    periods = []
    steps = []
    rows = []
    loads = []
    out = None

    while True:
        counts = model.counts()
        state = model.flat((i, x, v))
        trial = _rk4(state, counts, closed, p, supply, dt)

        threshold = None
        if closed and trial[1] >= p.x_open:
            threshold = p.x_open
            next_closed = False
        elif (not closed) and trial[1] <= p.x_close:
            threshold = p.x_close
            next_closed = True

        if threshold is None:
            state = trial
        else:
            # -- event: integrate to the crossing, switch, finish the step --
            f = _hermite_cross_fraction(
                x, v, trial[1], trial[2], dt, threshold
            )
            f = min(max(f, 0.0), 1.0)
            h1 = f * dt
            state = _rk4(state, counts, closed, p, supply, h1)
            t_cross = t + h1
            was_closed = closed
            closed = next_closed
            model.load(state)

            if was_closed and not closed:
                # -- NC opening: phase E of the current machine period ------
                _phase_e(machine, pc, a_w, c_w)
                names_now = energized_names(machine)
                n_e = len(names_now)

                current = model.total()
                current_max = max(current_max, abs(current))
                periods.append(t_cross - t_prev_open)
                steps.append((n_w, n_e))
                loads.append(
                    (n_w, n_e, cohort_max, current_prev_open,
                     current_max, current)
                )

                a = machine.read_register("A")
                c = machine.read_register("C")
                rows.append((pc, a, c))
                if machine._level(machine.control["OUT"]) == 1:
                    out = a

                t_prev_open = t_cross
                current_prev_open = current
                current_max = abs(current)
                if pc == HLT_ADDR:
                    break
                model.switch(names_now)
                n = n_e
            else:
                # -- NC closing: phase W of the next machine period ---------
                pc, a_w, c_w = _phase_w(machine)
                names_now = energized_names(machine)
                n_w = len(names_now)
                model.switch(names_now)
                n = n_w

            cohort_max = max(cohort_max, len(model.cohorts))
            # remainder of the step in the new contact state and coil set
            counts = model.counts()
            base = (state[0], state[1], state[2])
            state = _rk4(
                model.flat(base), counts, closed, p, supply, dt - h1
            )

        i, x, v = state[0], state[1], state[2]
        model.load(state)
        t += dt
        current_max = max(current_max, abs(model.total()))
        cohort_max = max(cohort_max, len(model.cohorts))

        if not (
            math.isfinite(i)
            and math.isfinite(x)
            and math.isfinite(v)
            and math.isfinite(model.total())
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
        if max_periods is not None and len(periods) >= max_periods:
            break

    machine.out = out
    machine.periods = len(periods)
    machine.total_time = sum(periods)
    return periods, steps, rows, loads


# ---------------------------------------------------------------------------
# Cohort vs brute-force per-coil check
# ---------------------------------------------------------------------------


def cohort_exactness(program=1, dt=DT, supply=None):
    """Run one period as cohorts and as independent coils; return the error.

    Returns ``(cohort_load, brute_load, max_coils, rel_error)`` where the
    loads are the last ``(n_W, n_E, cohorts, I_start, I_max, I_end)`` tuples.
    """
    supply = supply or Supply()

    def run(merge):
        machine = RomPcSelectorMachine(program)
        machine.reset()
        _periods, _steps, _rows, loads = integrate_coils(
            machine, supply, None, dt, merge=merge, max_periods=1
        )
        return loads[-1]

    cohort_load = run(True)
    brute_load = run(False)
    # The coil count is the load of the closed half plus the open half; the
    # larger of the two is the largest number of energized coils in the period.
    max_coils = max(cohort_load[0], cohort_load[1])

    errors = []
    for index in (4, 5):  # I_max and I_end
        reference = abs(brute_load[index])
        if reference > 0.0:
            errors.append(abs(cohort_load[index] - brute_load[index]) / reference)
        else:
            errors.append(abs(cohort_load[index] - brute_load[index]))
    return cohort_load, brute_load, max_coils, max(errors)


# ---------------------------------------------------------------------------
# One full verified program
# ---------------------------------------------------------------------------


def run_coils(program, supply=None, params=None, dt=DT):
    """Build, reset (no seed, no warm-up), run and verify one program."""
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

    if (
        machine.read_pc() != 0
        or machine.read_register("A") != 0
        or machine.read_register("C") != 0
    ):
        raise AssertionError("machine is not in its reset state at clock start")

    periods, steps, rows, loads = integrate_coils(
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
        results[program] = run_coils(program, supply)

    # Reset from arbitrary injected latch states returns to PC=0, A=C=0.
    probe = RomPcSelectorMachine(1)
    checked = 0
    for value in (1, 7, 42, 1234, 99991, 305419896, 271828182, 161803398):
        probe.assert_reset(_inject_seed(probe, value))
        checked += 1
    if checked != 8:
        raise AssertionError(f"checked {checked} injected states, want 8")

    # The coil set really changes between phases.
    all_steps = [pair for _, _, steps, _, _ in results.values() for pair in steps]
    n_values = {n for pair in all_steps for n in pair}
    if len(n_values) < 2:
        raise AssertionError(f"the machine load never changed: n={n_values}")

    # Cohort grouping must reproduce the independent per-coil simulation.
    cohort_load, brute_load, max_coils, rel_error = cohort_exactness(
        program=1, dt=DT, supply=supply
    )
    tolerance = 1.0e-6
    if rel_error > tolerance:
        raise AssertionError(
            f"cohort model differs from the per-coil simulation:"
            f" rel={rel_error:.3e} > {tolerance:.0e}\n"
            f"  cohort: {cohort_load}\n  brute:  {brute_load}"
        )

    table_program = 1
    table_periods = results[table_program][1]
    table_loads = results[table_program][4]
    if max(table_periods) - min(table_periods) <= 0.0:
        raise AssertionError(
            f"program {table_program}: the period did not vary step to step"
        )

    print("PER-COIL COUPLING OK")
    for program in PROGRAMS:
        print(f"PROGRAM {program} MATCH")
    print("NO SEEDS")
    print("NO WARMUP")
    print("RESET OK")
    print("DIRECT DATAPATH")
    print("COHORT EXACT")

    for program in PROGRAMS:
        periods = results[program][1]
        print(f"PERIOD PROGRAM {program} {_mean(periods) * 1e3:.4f} ms")
    print(f"BASELINE {baseline * 1e3:.4f} ms")

    total_time = sum(sum(r[1]) for r in results.values())
    total_periods = sum(len(r[1]) for r in results.values())
    aggregate = total_time / total_periods
    delta = (aggregate - baseline) / baseline * 100.0
    print(f"DELTA {delta:+.4f} percent")
    print(
        f"COHORT CHECK program 1: rel error {rel_error:.3e}"
        f" over {max_coils} coils (tolerance {tolerance:.0e})"
    )
    print(
        f"COIL tau=L/Rcoil {TAU_COIL * 1e6:.2f} us"
        f"  merge eps {MERGE_EPS:.0e} A"
    )

    # -- per-period table ----------------------------------------------------
    start = min(2, max(0, len(table_periods) - TABLE_ROWS))
    shown = min(TABLE_ROWS, len(table_periods) - start)
    print()
    print(
        f"Per-coil load, program {table_program} "
        f"(Rcoil={RCOIL:.0f} ohm, Rs={RS_DEFAULT:.1f} ohm):"
    )
    print(
        "  period   n at W   n at E   cohorts   I start   I max   I end"
        "   period (ms)"
    )
    print("  " + "-" * 76)
    for k in range(start, start + shown):
        n_w, n_e, cohorts, i0, imax, i1 = table_loads[k]
        print(
            f"  {k:6d}   {n_w:6d}   {n_e:6d}   {cohorts:7d}"
            f"   {i0 * 1e3:7.3f}   {imax * 1e3:6.3f}   {i1 * 1e3:6.3f}"
            f"   {table_periods[k] * 1e3:10.5f}"
        )
    print(
        f"  I in mA; spread over {len(table_periods)} periods:"
        f" {min(table_periods) * 1e3:.5f} .. {max(table_periods) * 1e3:.5f} ms"
    )
    return 0


def run_demo(program):
    machine, periods, steps, rows, loads = run_coils(program, Supply())
    t = 0.0
    for k, ((pc, a, c), (n_w, n_e), (_, _, cohorts, i0, imax, i1), period) in enumerate(
        zip(rows, steps, loads, periods)
    ):
        print(
            f"p{k:02d} t={t * 1e3:9.4f} ms  PC={pc}  A={a:2d}  C={c:2d}"
            f"  nW={n_w:3d}  nE={n_e:3d}  cohorts={cohorts:3d}"
            f"  I={i1 * 1e3:7.3f} mA  T={period * 1e3:8.4f} ms"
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
