#!/usr/bin/env python3
"""Cohort armatures: relay-state transitions are continuous between crossings.

``coupled_coils.py`` models every energized machine relay coil as an RL element
and integrates the buzzer against that per-coil load, but the machine itself is
still a logical relay network that is re-solved instantly at every NC crossing:
the relay set jumps from the old state to the solved new state in zero time.

This module gives the machine relays an *armature*.  Each coil cohort of
``coupled_coils`` carries, besides its current ``i``, an armature position ``x``
and velocity ``v`` obeying the same mechanical equation as the buzzer::

    m x'' + b x' + k x = c_m i^2

with ``m, b, k, x0, x_open, x_close`` taken from ``analog_clock.Params``.  A
NO contact closes (and the NC contact opens) only when ``x`` crosses
``x_open``; the NC contact closes again only when ``x`` falls back to
``x_close``.  The relay's logical state is therefore the *settled contact set*,
not the instantaneous output of a network solve.

The magnetic coefficient of a machine relay
-------------------------------------------
``analog_clock.Params.c`` belongs to the buzzer coil (``R = 100 ohm``).  A
machine relay coil has ``Rcoil = 1500 ohm``, so at the same 12 V it carries
``R/Rcoil`` of the buzzer current, i.e. ``1/15``.  With the buzzer's ``c`` its
static deflection would be ``c (V/Rcoil)^2 / k = 3.2 um``, far below
``x_open = 150 um``: it could never pull in.  The force coefficient is
therefore scaled by ``(Rcoil/R)^2``::

    c_m = c * (Rcoil / R)^2 = 1125 N/A^2

so a machine relay at its nominal current produces the same magnetic force as
the buzzer at *its* nominal current, and the same armature mechanics then give
a comparable pull-in time.  This is a documented scaling, not a measurement;
everything else (m, b, k, x_open, x_close, x0) is reused unchanged.

How a transition is committed (the settle criterion)
----------------------------------------------------
At a buzzer crossing the machine is solved exactly as before (the existing
fixed-point solve), which yields the target energized set ``T``.  Let ``S`` be
the settled set before the solve and ``S xor T`` the relays that change.  They
are grouped into cohorts (all pull-ins share the target coil current; releases
are grouped by the current of the cohort they leave).  The armature of each
group is integrated from its settled start position with the group's coil
current trajectory (RL rise for a pull-in, RL decay for a release).  The phase
settle time is the *largest* crossing time of those groups: the phase is
committed when every changing contact has crossed its threshold -- that is, all
contacts of the transition have settled::

    tau_settle = max over changing cohorts of
        (time for x to reach x_open   when the relay pulls in)
        (time for x to reach x_close  when the relay releases)

The coil set that loads the shared supply is switched to ``T`` at
``t_cross + tau_settle``, not at ``t_cross``: until the contacts have physically
moved the old coils remain connected to the supply, and the new coils are driven
but excluded from the supply drop (exactly the policy ``coupled_coils`` already
uses for freewheeling currents).  If a buzzer crossing arrived before a
transition settled, the transition would be forced at that crossing; ``--test``
asserts that this never happens for the five programs.

What is simplified (honest list)
--------------------------------
* **Cohorts, not 833 armatures.**  Coils that share a current history share one
  armature; ``coupled_coils`` already merges them to ``1e-12 A``.
* **One settle wave per phase.**  ``T`` is the final fixed point of the network,
  so every changing relay is integrated at once with its target current.  The
  causal order inside the wave (relay A closing before B gets current) is not
  resolved; collapsing it can only *shorten* the estimated settle time.
* **The pending current is not in the supply drop.**  While the armature
  travels, its coil current is modelled (to drive the force) but, like a
  freewheeling current, it does not lower the terminal voltage until the
  contact settles.
* **Start positions are the static equilibria.**  A releasing armature starts
  at ``c_m i0^2 / k`` (the position it held while energized) and a pulling one
  at rest; each phase is asserted to settle fully before the next, so no
  half-travelled armature is carried across a crossing.
* **The machine's register/PC values are read from the solved target.**  The
  values do not change while the armature travels (the machine holds during a
  phase), so the trace row equals the target; only its commit *time* is gated.

Only the Python standard library is used.  Run from the repository root:

    python relay/coupled_transitions.py --test
    python relay/coupled_transitions.py --run 1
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
from coupled_coils import (
    MERGE_EPS,
    TAU_COIL,
    CoilModel,
    _hermite_cross_fraction,
    _rk4,
    energized_names,
)
from coupled_step_clock import _phase_e, _phase_w
from machine import _bit
from rom_pc_machine import HLT_ADDR, PROGRAMS, _inject_seed, emulate
from rom_pc_selector import BOOT_NODES, RomPcSelectorMachine, check_bank

# Fixed resolution of the armature sub-integration (s).  The settle instant is a
# property of the mechanical model, so it is computed at a resolution fine
# enough that it does not depend on the main integration step.
ARM_DT = 1.0e-6
# A transition that has not settled after this long is declared stuck.
MAX_SETTLE = 0.02

# Force coefficient of a machine relay (see the module docstring).
_C_PARAMS = Params()
C_M = _C_PARAMS.c * (RCOIL / _C_PARAMS.R) ** 2

# Periods shown in the per-phase table of --test.
TABLE_ROWS = 8

SETTLE_CRITERION = (
    "SETTLE CRITERION: a phase commits when every changing cohort's armature "
    "has crossed its contact threshold "
    "(pull-in x>=x_open, release x<=x_close); tau = slowest cohort"
)


# ---------------------------------------------------------------------------
# Armature mechanics
# ---------------------------------------------------------------------------


def armature_cross_time(mode, i0, i_ss, params=None, c_m=C_M, dt=ARM_DT,
                        max_time=MAX_SETTLE):
    """Time for one cohort armature to cross its contact threshold.

    ``mode`` is ``"pull"`` (coil current rises ``i0 -> i_ss``, threshold
    ``x_open``) or ``"release"`` (current decays from ``i0``, threshold
    ``x_close``).  The current is the RL trajectory with ``tau = L / Rcoil``.
    Returns the crossing time (s), or ``None`` if it does not cross in
    ``max_time``.
    """
    p = params or Params()
    tau = p.L / RCOIL

    def current(t):
        if mode == "release":
            return i0 * math.exp(-t / tau)
        return i_ss * (1.0 - math.exp(-t / tau))

    if mode == "release":
        x = c_m * i0 * i0 / p.k          # static equilibrium while energized
        threshold = p.x_close
        if x <= threshold:
            return 0.0
    else:
        x = 0.0
        threshold = p.x_open
        if x >= threshold:
            return 0.0
    v = 0.0
    t = 0.0

    def accel(xx, vv, tt):
        return (c_m * current(tt) ** 2 - p.b * vv - p.k * (xx - p.x0)) / p.m

    for _ in range(int(max_time / dt)):
        k1x, k1v = v, accel(x, v, t)
        k2x = v + 0.5 * dt * k1v
        k2v = accel(x + 0.5 * dt * k1x, v + 0.5 * dt * k1v, t + 0.5 * dt)
        k3x = v + 0.5 * dt * k2v
        k3v = accel(x + 0.5 * dt * k2x, v + 0.5 * dt * k2v, t + 0.5 * dt)
        k4x = v + dt * k3v
        k4v = accel(x + dt * k3x, v + dt * k3v, t + dt)
        x += dt / 6.0 * (k1x + 2.0 * k2x + 2.0 * k3x + k4x)
        v += dt / 6.0 * (k1v + 2.0 * k2v + 2.0 * k3v + k4v)
        t += dt
        if mode == "pull" and x >= threshold:
            return t
        if mode == "release" and x <= threshold:
            return t
    return None


def transition_settle(old_states, new_states, model, i_buzzer, closed,
                      supply, params=None):
    """Settle time and groups of one machine transition.

    ``model`` is the coil model of the *settled old* set (the switch to the new
    set is delayed until the armatures settle).  Returns
    ``(settle, groups)`` where each group is ``(mode, count, i0, i_ss, time)``
    and ``settle`` is the largest ``time`` (``None`` if a group is stuck).
    """
    p = params or Params()

    on_current = sum(c[0] * c[1] for c in model.cohorts)
    load = on_current + (i_buzzer if closed else 0.0)
    voltage = supply.V0 - supply.Rs * load
    i_ss = max(voltage, 0.0) / supply.Rcoil

    pull = [n for n, v in new_states.items() if v and not old_states.get(n, False)]
    release = [n for n, v in old_states.items() if v and not new_states.get(n, False)]

    groups = []
    if pull:
        t = armature_cross_time("pull", 0.0, i_ss, p)
        groups.append(("pull", len(pull), 0.0, i_ss, t))

    by_current = {}
    for name in release:
        cohort = model.by_name.get(name)
        i0 = cohort[1] if cohort is not None else 0.0
        key = round(i0, 9)
        by_current[key] = by_current.get(key, 0) + 1

    for i0, count in by_current.items():
        t = armature_cross_time("release", i0, 0.0, p)
        groups.append(("release", count, i0, 0.0, t))

    times = [g[4] for g in groups if g[4] is not None]
    if any(g[4] is None for g in groups):
        settle = None
    else:
        settle = max(times) if times else 0.0
    return settle, groups


# ---------------------------------------------------------------------------
# The coupled integration with continuous transitions
# ---------------------------------------------------------------------------


def integrate_transitions(machine, supply=None, params=None, dt=DT):
    """Integrate buzzer, per-coil load and cohort armatures together.

    ``machine`` must already be reset (no seed).  No warm-up.  Returns
    ``(periods, steps, rows, loads, phases)``:

    periods[k]  duration of machine period k (opening to opening, s)
    steps[k]    ``(n_W, n_E)`` energized machine coils in each half
    rows[k]     ``(PC, A, C)`` committed at the end of period k
    loads[k]    as in ``coupled_coils.integrate_coils``
    phases[k]   ``(period, half, n_changed, settle, n_groups)`` for each
                half-phase in order (``half`` is ``"W"`` or ``"E"``)
    """
    p = params or Params()
    supply = supply or Supply()

    i = x = v = 0.0
    closed = True
    t = 0.0

    model = CoilModel(merge=True)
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
    phases = []
    out = None

    # A transition whose armatures are still travelling: the coil set switches
    # to ``pending_target`` at ``pending_until``.
    pending_target = None
    pending_until = None
    pending_overruns = 0

    def force_pending():
        nonlocal pending_target, pending_until, pending_overruns
        if pending_target is not None:
            model.switch(pending_target)
            pending_target = None
            pending_until = None
            pending_overruns += 1

    while True:
        counts = model.counts()
        state = model.flat((i, x, v))

        # -- armature settle event inside this step --------------------------
        if pending_target is not None and pending_until <= t + dt:
            h1 = max(pending_until - t, 0.0)
            state = _rk4(state, counts, closed, p, supply, h1)
            i, x, v = state[0], state[1], state[2]
            model.load(state)
            model.switch(pending_target)
            pending_target = None
            pending_until = None
            counts = model.counts()
            state = _rk4(
                model.flat((i, x, v)), counts, closed, p, supply, dt - h1
            )
            i, x, v = state[0], state[1], state[2]
            model.load(state)
            t += dt
            current_max = max(current_max, abs(model.total()))
            cohort_max = max(cohort_max, len(model.cohorts))
            if not (
                math.isfinite(i) and math.isfinite(x) and math.isfinite(v)
                and math.isfinite(model.total())
            ):
                raise NoOscillation(f"numerical blow-up at t={t:.6g} s")
            if abs(i) > MAX_I or abs(x) > MAX_X:
                raise NoOscillation(
                    f"trajectory not bounded at t={t:.6g} s:"
                    f" i={i:.4g} A x={x:.4g} m"
                )
            if t - t_prev_open > MAX_PERIOD_TIME:
                raise NoOscillation(
                    f"no oscillation at t={t:.6g} s: i={i:.4g} A"
                    f" x={x:.4g} m closed={closed}"
                )
            continue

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
            # -- buzzer event: integrate to the crossing, switch, finish -----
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

            old_states = dict(machine.result.states)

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
                half = "E"
            else:
                # -- NC closing: phase W of the next machine period ---------
                pc, a_w, c_w = _phase_w(machine)
                names_now = energized_names(machine)
                n_w = len(names_now)
                half = "W"

            new_states = dict(machine.result.states)
            settle, groups = transition_settle(
                old_states, new_states, model,
                state[0], closed, supply, p,
            )
            n_changed = sum(1 for nm in new_states
                            if bool(new_states[nm]) != bool(old_states.get(nm)))
            phases.append((len(phases), half, n_changed, settle, len(groups)))

            if pending_target is not None:
                force_pending()
            if settle is None:
                model.switch(names_now)   # stuck: commit immediately
            else:
                pending_target = set(names_now)
                pending_until = t_cross + settle

            cohort_max = max(cohort_max, len(model.cohorts))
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

    if pending_target is not None:
        force_pending()

    machine.out = out
    machine.periods = len(periods)
    machine.total_time = sum(periods)
    machine.transition_overruns = pending_overruns
    return periods, steps, rows, loads, phases


# ---------------------------------------------------------------------------
# One full verified program
# ---------------------------------------------------------------------------


def run_transitions(program, supply=None, params=None, dt=DT):
    """Build, reset (no seed, no warm-up), run and verify one program.

    Returns ``(machine, periods, steps, rows, loads, phases)``.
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

    if (
        machine.read_pc() != 0
        or machine.read_register("A") != 0
        or machine.read_register("C") != 0
    ):
        raise AssertionError("machine is not in its reset state at clock start")

    periods, steps, rows, loads, phases = integrate_transitions(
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
    return machine, periods, steps, rows, loads, phases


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
        results[program] = run_transitions(program, supply)

    # Reset from arbitrary injected latch states returns to PC=0, A=C=0.
    probe = RomPcSelectorMachine(1)
    checked = 0
    for value in (1, 7, 42, 1234, 99991, 305419896, 271828182, 161803398):
        probe.assert_reset(_inject_seed(probe, value))
        checked += 1
    if checked != 8:
        raise AssertionError(f"checked {checked} injected states, want 8")

    # Every transition settled before the next buzzer crossing.
    for program in PROGRAMS:
        machine = results[program][0]
        if machine.transition_overruns:
            raise AssertionError(
                f"program {program}: {machine.transition_overruns} transitions"
                f" were forced at a crossing (did not settle in time)"
            )

    # The coil set really changes between phases.
    all_steps = [pair for _, _, steps, _, _, _ in results.values() for pair in steps]
    n_values = {n for pair in all_steps for n in pair}
    if len(n_values) < 2:
        raise AssertionError(f"the machine load never changed: n={n_values}")

    # The settle time really varies: it is the slowest cohort, not a constant.
    all_settles = [
        settle
        for _, _, _, _, _, phases in results.values()
        for _, _, _, settle, _ in phases
        if settle is not None
    ]
    if not all_settles:
        raise AssertionError("no transition settle time was measured")
    if max(all_settles) - min(all_settles) <= 0.0:
        raise AssertionError("every transition settled in the same time")

    table_program = 1
    table = results[table_program]
    table_periods = table[1]
    table_phases = table[5]
    if max(table_periods) - min(table_periods) <= 0.0:
        raise AssertionError(
            f"program {table_program}: the period did not vary step to step"
        )

    print("CONTINUOUS TRANSITIONS OK")
    for program in PROGRAMS:
        print(f"PROGRAM {program} MATCH")
    print("NO SEEDS")
    print("NO WARMUP")
    print("RESET OK")
    print("DIRECT DATAPATH")
    print(SETTLE_CRITERION)
    print(
        f"NO TRANSITION OVERRAN A CROSSING"
        f" (c_m={C_M:.1f} N/A^2 from Rcoil={RCOIL:.0f}/{Params().R:.0f} ohm,"
        f" tau_coil={TAU_COIL * 1e6:.2f} us)"
    )

    for program in PROGRAMS:
        periods = results[program][1]
        print(f"PERIOD PROGRAM {program} {_mean(periods) * 1e3:.4f} ms")
    print(f"BASELINE {baseline * 1e3:.4f} ms")

    total_time = sum(sum(r[1]) for r in results.values())
    total_periods = sum(len(r[1]) for r in results.values())
    aggregate = total_time / total_periods
    delta = (aggregate - baseline) / baseline * 100.0
    print(f"DELTA {delta:+.4f} percent")

    # -- per-phase settle table ---------------------------------------------
    start = min(2, max(0, len(table_phases) - TABLE_ROWS))
    shown = min(TABLE_ROWS, len(table_phases) - start)
    print()
    print(
        f"Armature settle times, program {table_program} "
        f"(x_open={Params().x_open * 1e6:.0f} um,"
        f" x_close={Params().x_close * 1e6:.0f} um):"
    )
    print("  phase   half   changed   cohorts   settle (ms)")
    print("  " + "-" * 48)
    for k in range(start, start + shown):
        period, half, n_changed, settle, n_groups = table_phases[k]
        settle_text = "stuck" if settle is None else f"{settle * 1e3:.4f}"
        print(
            f"  {period:6d}   {half:^4s}   {n_changed:7d}   {n_groups:7d}"
            f"   {settle_text:>10s}"
        )
    print(
        f"  settle over all phases: {min(all_settles) * 1e3:.4f} .."
        f" {max(all_settles) * 1e3:.4f} ms"
        f"  (mean {_mean(all_settles) * 1e3:.4f} ms)"
    )
    return 0


def run_demo(program):
    machine, periods, steps, rows, loads, phases = run_transitions(
        program, Supply()
    )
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
    settles = [s for _, _, _, s, _ in phases if s is not None]
    print(
        f"mean period {_mean(periods) * 1e3:.4f} ms"
        f"  total {sum(periods) * 1e3:.4f} ms"
        f"  mean settle {_mean(settles) * 1e3:.4f} ms"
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
