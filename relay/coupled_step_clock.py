#!/usr/bin/env python3
"""Step-coupled relay clock: the machine is re-solved at every phase crossing.

``coupled_clock.py`` closes the electrical loop only at period granularity: it
solves the machine once with the uncoupled clock, records how many relay coils
are energized in each phase, and then integrates the buzzer against that fixed
schedule.  Here the two models are advanced together, step by step:

* the buzzer ODE of ``analog_clock.py`` is integrated with dt = 1e-5 s;
* at every NC contact crossing the machine is solved for the next phase
  (E at an opening, W at a closing, exactly the order of
  ``rom_pc_machine.RomPcMachine._period``);
* the load ``n`` -- the number of energized machine relay coils in the state
  the solve just produced -- is fed straight back into the buzzer supply.

There is no precomputed phase schedule.  The E/W schedule of the machine and
the buzzer period emerge from the integration and the machine solves alone.

Model
-----
The buzzer is the physical relay of ``analog_clock.Params``::

    NC contact closed:   L di/dt = V - R i
    NC contact open:     L di/dt = - R i
    armature:            m x'' + b x' + k x = c i^2

with the same contact hysteresis (opens at ``x_open``, closes at ``x_close``)
and the same semi-implicit Euler step.  The supply is shared with the machine,
so while the NC contact is closed the terminal voltage is the loaded divider
of ``coupled_clock.loaded_voltage``::

    V = (V0 - Rs i) / (1 + Rs n / Rcoil)

``n`` is read live from ``machine.result.states`` after every phase solve,
excluding ``RC.buzz.K`` (it is the buzzer coil, already represented by ``i``).
While the NC contact is open the buzzer coil is disconnected from the supply
and freewheels through its own resistance, so ``n`` does not enter the buzzer
equation there -- it still changes the machine's own supply.  ``n`` is held
constant between two crossings, i.e. the load step is applied at the crossing
(the interpolation gives the crossing time, the load changes on the next dt).

Clock warm-up
-------------
The buzzer is a mechanical oscillator: from rest its first periods are
transient (measured here: 4.99, 5.22, 5.27, 5.28, ... ms).  Exactly as
``coupled_clock.WARMUP_OPENINGS`` does, the clock alone is run for ten NC
openings before the machine is clocked, so the reported periods describe the
coupled limit cycle and not the pull-in transient.  During the warm-up the
machine is held in its reset state (never clocked) and the buzzer sees that
state's coil count.  From the first machine period on, every crossing solves
the machine.

Only the Python standard library is used.  Run from the repository root:

    python relay/coupled_step_clock.py --test
    python relay/coupled_step_clock.py --run 1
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
    loaded_voltage,
)
from machine import _bit
from rom_pc_machine import HLT_ADDR, PROGRAMS, _inject_seed, emulate
from rom_pc_selector import BOOT_NODES, RomPcSelectorMachine, check_bank

# NC openings run before the machine is clocked (clock-only warm-up).
WARMUP_OPENINGS = 10
# Periods shown in the per-step table of --test.
TABLE_ROWS = 8


# ---------------------------------------------------------------------------
# Reading the machine load
# ---------------------------------------------------------------------------


def energized_load(machine):
    """Energized relay coils in the current machine state, minus the buzzer.

    ``RC.buzz.K`` is the buzzer coil itself: its current is ``i`` in the ODE,
    so counting it as a machine load would count it twice.
    """
    return sum(
        1
        for name, value in machine.result.states.items()
        if value and name != "RC.buzz.K"
    )


# ---------------------------------------------------------------------------
# The two machine phases, split so the buzzer can be integrated between them
# ---------------------------------------------------------------------------


def _phase_w(machine):
    """Phase W (NC closed, STEP=0), with the checks of ``RomPcMachine``."""
    pc = machine.read_pc()
    if machine._settle_step(True, True) != 0:
        raise AssertionError("phase W did not release STEP")
    if machine.read_pc() != pc:
        raise AssertionError("PC moved during phase W")
    if machine._active_address() != pc:
        raise AssertionError(
            f"decoder selected {machine._active_address()} for PC {pc}"
        )
    return pc, machine.read_register("A"), machine.read_register("C")


def _phase_e(machine, pc, a_after, c_after):
    """Phase E (NC open, STEP=1), with the checks of ``RomPcMachine``."""
    if machine._settle_step(True, False) != 1:
        raise AssertionError("analog STEP event did not assert STEP")
    if machine._active_address() != machine.read_pc():
        raise AssertionError("decoder does not follow the PC in phase E")
    machine.decoder_checks += 2

    a_now = machine.read_register("A")
    c_now = machine.read_register("C")
    if (a_now, c_now) != (a_after, c_after):
        raise AssertionError(
            f"phase E changed registers: "
            f"{(a_after, c_after)} -> {(a_now, c_now)}"
        )

    new_pc = machine.read_pc()
    if new_pc == pc:
        pass  # HALT froze the PC
    elif new_pc == pc + 1:
        machine.pc_increments += 1
    else:
        machine.pc_loads += 1
    machine.pulses += 1


# ---------------------------------------------------------------------------
# The coupled integration
# ---------------------------------------------------------------------------


def integrate_coupled(
    machine, supply=None, params=None, warmup=WARMUP_OPENINGS, dt=DT
):
    """Integrate the buzzer while solving the machine at every crossing.

    ``machine`` must already be reset (no seed).  Returns
    ``(periods, steps, rows)``:

    periods[k]  duration of machine period k (opening to opening, s)
    steps[k]    ``(n_W, n_E)`` -- the load during the closed and open half of
                machine period k, read from the solve that produced it
    rows[k]     ``(PC, A, C)`` committed at the end of machine period k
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
        # -- one integration step at the current load --------------------
        if closed:
            di = (loaded_voltage(i, n, supply) - p.R * i) / p.L
        else:
            di = (-p.R * i) / p.L
        dv = (p.c * i * i - p.b * v - p.k * (x - p.x0)) / p.m

        i_next = i + di * dt
        v_next = v + dv * dt
        x_next = x + v_next * dt  # semi-implicit, as in analog_clock.simulate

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

        if not (math.isfinite(i) and math.isfinite(x) and math.isfinite(v)):
            raise NoOscillation(f"numerical blow-up at t={t:.6g} s")
        if abs(i) > MAX_I or abs(x) > MAX_X:
            raise NoOscillation(
                f"trajectory not bounded at t={t:.6g} s: i={i:.4g} A x={x:.4g} m"
            )

        if t_cross is None:
            if t - t_prev_open > MAX_PERIOD_TIME:
                raise NoOscillation(
                    f"no oscillation at t={t:.6g} s: i={i:.4g} A x={x:.4g} m"
                    f" closed={closed}"
                )
            continue

        if was_closed and not closed:
            # -- NC opening: phase E of the current machine period -------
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
            # -- NC closing: phase W of the next machine period ----------
            if start_next:
                started = True
                start_next = False
            if started:
                pc, a_w, c_w = _phase_w(machine)
                n_w = energized_load(machine)
                n = n_w
            else:
                n = n_idle

    machine.out = out
    machine.periods = len(periods)
    machine.total_time = sum(periods)
    return periods, steps, rows


# ---------------------------------------------------------------------------
# One full verified program
# ---------------------------------------------------------------------------


def run_coupled(program, supply=None, params=None, warmup=WARMUP_OPENINGS):
    """Build, reset (no seed), run coupled and verify one program.

    Returns ``(machine, periods, steps, rows)``.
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

    periods, steps, rows = integrate_coupled(machine, supply, params, warmup)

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
    return machine, periods, steps, rows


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
        results[program] = run_coupled(program, supply)

    # Reset from arbitrary injected latch states returns to PC=0, A=C=0.
    probe = RomPcSelectorMachine(1)
    checked = 0
    for value in (1, 7, 42, 1234, 99991, 305419896, 271828182, 161803398):
        probe.assert_reset(_inject_seed(probe, value))
        checked += 1
    if checked != 8:
        raise AssertionError(f"checked {checked} injected states, want 8")

    # The load really changes between phases and the period really follows it.
    all_steps = [pair for _, _, steps, _ in results.values() for pair in steps]
    n_values = {n for pair in all_steps for n in pair}
    if len(n_values) < 2:
        raise AssertionError(f"the machine load never changed: n={n_values}")
    table_program = 1
    table_periods = results[table_program][1]
    spread = max(table_periods) - min(table_periods)
    if spread <= 0.0:
        raise AssertionError(
            f"program {table_program}: the period did not vary step to step"
        )

    # Control: with no series resistance the load cannot reach the buzzer, so
    # the period must be the uncoupled one and must stop varying.  This is what
    # shows the variation above is caused by the coupling, not by the solver.
    control_periods = run_coupled(table_program, Supply(Rs=0.0))[1]
    control_mean = _mean(control_periods)
    control_spread = max(control_periods) - min(control_periods)
    if abs(control_mean - baseline) > 0.001 * baseline:
        raise AssertionError(
            f"Rs=0 control period {control_mean * 1e3:.5f} ms != baseline "
            f"{baseline * 1e3:.5f} ms"
        )
    if control_spread > 0.1 * spread:
        raise AssertionError(
            f"Rs=0 control still varies: spread {control_spread * 1e3:.6f} ms"
        )

    print("COUPLED STEP OK")
    for program in PROGRAMS:
        print(f"PROGRAM {program} MATCH")
    print("NO SEEDS")
    print("RESET OK")
    print("DIRECT DATAPATH")

    for program in PROGRAMS:
        periods = results[program][1]
        print(f"PERIOD PROGRAM {program} {_mean(periods) * 1e3:.4f} ms")
    print(f"BASELINE {baseline * 1e3:.4f} ms")

    total_time = sum(sum(periods) for _, periods, _, _ in results.values())
    total_periods = sum(len(periods) for _, periods, _, _ in results.values())
    aggregate = total_time / total_periods
    delta = (aggregate - baseline) / baseline * 100.0
    print(f"DELTA {delta:+.4f} percent")

    # -- per-step table ------------------------------------------------------
    steps = results[table_program][2]
    periods = table_periods
    start = min(2, max(0, len(periods) - TABLE_ROWS))
    shown = min(TABLE_ROWS, len(periods) - start)
    print()
    print(
        f"Per-step coupling, program {table_program} "
        f"(Rcoil={RCOIL:.0f} ohm, Rs={RS_DEFAULT:.1f} ohm):"
    )
    print("  period   n at W   n at E   period (ms)   vs previous")
    print("  " + "-" * 50)
    for k in range(start, start + shown):
        n_w, n_e = steps[k]
        previous = periods[k - 1] if k else None
        if previous is None:
            change = ""
        else:
            change = f"{(periods[k] - previous) * 1e3:+.5f} ms"
        print(
            f"  {k:6d}   {n_w:6d}   {n_e:6d}   {periods[k] * 1e3:10.5f}"
            f"   {change}"
        )
    print(
        f"  spread over {len(periods)} periods:"
        f" {min(periods) * 1e3:.5f} .. {max(periods) * 1e3:.5f} ms"
    )
    print(
        f"  Rs=0 control: period {control_mean * 1e3:.5f} ms"
        f" (baseline {baseline * 1e3:.5f}), spread {control_spread * 1e3:.6f} ms"
    )
    return 0


def run_demo(program):
    machine, periods, steps, rows = run_coupled(program, Supply())
    t = 0.0
    for k, ((pc, a, c), (n_w, n_e), period) in enumerate(
        zip(rows, steps, periods)
    ):
        print(
            f"p{k:02d} t={t * 1e3:9.4f} ms  PC={pc}  A={a:2d}  C={c:2d}"
            f"  nW={n_w:3d}  nE={n_e:3d}  T={period * 1e3:8.4f} ms"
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
