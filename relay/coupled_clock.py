#!/usr/bin/env python3
"""Electrically coupled relay clock: the machine loads the buzzer supply.

``analog_computer.py`` clocks the relay machine with the analog buzzer but
solves the two models independently: the clock supplies a period, the machine
consumes it, and nothing flows back.  Here the buzzer and the machine share one
supply, so every energized machine relay coil draws current through the same
series resistance as the buzzer coil and lowers the voltage the buzzer sees.

Model (SI units, integrated with the parameters of ``analog_clock.Params``)
--------------------------------------------------------------------------
Shared supply, source ``V0`` behind a series resistance ``Rs``.  The buzzer
coil current is ``i``; ``n`` machine relay coils of resistance ``Rcoil`` are
energized in the current phase.  The terminal voltage is the loaded divider

    V = V0 - Rs * (i + n * V / Rcoil)
      = (V0 - Rs * i) / (1 + Rs * n / Rcoil)

so ``V = V0`` when ``Rs = 0`` (the uncoupled clock) and ``V`` sags as the
machine draws more current.  The buzzer is integrated exactly as in
``analog_clock.py`` with that loaded voltage:

    NC contact closed:   L di/dt = V - R i
    NC contact open:     L di/dt = - R i
    armature:            m x'' + b x' + k x = c i^2

with the same contact hysteresis (opens at ``x_open``, closes at
``x_close``) and the same semi-implicit Euler step.

Machine loading
---------------
``n`` is read from the solved machine state (``RomPcSelectorMachine``'s
``result.states``) at each phase solve, minus ``RC.buzz.K`` -- that relay *is*
the buzzer coil already represented by ``i``, so counting it would double it.
Every other energized coil, clock-side relays included, counts.

One analog period is one machine period.  The machine executes phase W then
phase E inside one period; the buzzer period runs from one NC opening to the
next.  The STEP event (the NC opening) starts phase E, so the E/W split of a
period is taken from the contact state: E while the NC contact is open, W
while it is closed.  The analog model has no physical edge-relay delay, so
this is the documented mapping, not a measured one.

Documented simplification (the task's period-granularity fallback)
------------------------------------------------------------------
The machine's phase schedule (how many relays are energized in each phase of
each period) is timing independent: the relay machine is a clocked sequential
circuit whose state sequence does not depend on how long a period lasts.  The
schedule is therefore solved once with the uncoupled clock, and the buzzer is
then integrated with that load schedule.  This is closed by feeding the
coupled periods back into the machine and checking that the schedule and the
trace are unchanged (``--test`` does exactly that).  There is no per-step
feedback from the buzzer waveform into the machine solver.

Only the Python standard library is used.  Run from the repository root:

    python relay/coupled_clock.py --test
    python relay/coupled_clock.py --run 1
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass

from analog_clock import DT, Params, _frac, analyze
from analog_computer import measured_periods
from machine import _bit
from rom_pc_machine import PROGRAMS, _inject_seed, emulate
from rom_pc_selector import BOOT_NODES, RomPcSelectorMachine, check_bank

# Nominal resistance of one relay coil (ohm): a 12 V, ~8 mA relay.
RCOIL = 1500.0
# Series resistance of the shared supply used for the five-program report (ohm)
# and the sweep demanded by the task.
RS_DEFAULT = 5.0
RS_SWEEP = (0.0, 5.0, 20.0)
# Openings discarded before the machine load schedule is applied.  Ten periods
# put the buzzer on its limit cycle before the load step.
WARMUP_OPENINGS = 10
# A period that takes longer than this has stopped oscillating.
MAX_PERIOD_TIME = 0.05
# Hard bounds against numerical blow-up.
MAX_I = 10.0
MAX_X = 1.0e-2


class NoOscillation(RuntimeError):
    """Raised when the loaded buzzer stops oscillating or blows up."""


@dataclass(frozen=True)
class Supply:
    """Shared supply: source, series resistance and one relay coil."""

    V0: float = Params().V
    Rs: float = RS_DEFAULT
    Rcoil: float = RCOIL


# ---------------------------------------------------------------------------
# Coupled buzzer integration
# ---------------------------------------------------------------------------


def loaded_voltage(i_buzzer, n_energized, supply):
    """Terminal voltage with ``n_energized`` machine coils across the supply.

    Solves ``V = V0 - Rs * (i + n * V / Rcoil)`` for ``V``.
    """
    if supply.Rs == 0.0:
        return supply.V0
    return (supply.V0 - supply.Rs * i_buzzer) / (
        1.0 + supply.Rs * n_energized / supply.Rcoil
    )


def integrate_coupled(schedule, supply, params=None, warmup=WARMUP_OPENINGS, dt=DT):
    """Integrate the buzzer over the machine schedule; return the periods (s).

    ``schedule`` is one ``(n_W, n_E)`` pair per machine period: the number of
    energized machine coils during phase W (NC contact closed) and phase E
    (NC contact open).  The buzzer is first run unloaded for ``warmup`` NC
    openings, then the schedule is applied period by period.  The returned
    list has exactly ``len(schedule)`` entries.
    """
    p = params or Params()
    if not schedule:
        return []

    i = x = v = 0.0
    closed = True
    t = 0.0
    openings = 0
    started = False
    period = 0
    t_open = 0.0
    periods = []

    while not (started and period >= len(schedule)):
        if started:
            n = schedule[period][0] if closed else schedule[period][1]
        else:
            n = 0

        v_term = loaded_voltage(i, n, supply)
        if closed:
            di = (v_term - p.R * i) / p.L
        else:
            di = (-p.R * i) / p.L
        dx = v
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

        if t_cross is not None and was_closed and not closed:  # NC opening
            openings += 1
            if started:
                periods.append(t_cross - t_open)
                period += 1
            elif openings > warmup:
                started = True
                period = 0
            t_open = t_cross

        if t - t_open > MAX_PERIOD_TIME:
            raise NoOscillation(
                f"no oscillation at t={t:.6g} s: i={i:.4g} A x={x:.4g} m"
                f" closed={closed}"
            )

    return periods


# ---------------------------------------------------------------------------
# Machine with a recorded phase-load schedule
# ---------------------------------------------------------------------------


class CoupledMachine(RomPcSelectorMachine):
    """``RomPcSelectorMachine`` that records the energized-coil count per phase.

    The machine itself is unchanged; ``_settle_step`` is wrapped so every phase
    solve appends ``(n_energized, 'W' | 'E')``.  ``RC.buzz.K`` is excluded: it
    is the buzzer coil, already represented by the buzzer current.
    """

    def __init__(self, program):
        super().__init__(program)
        self.phase_loads = []

    def _settle_step(self, k, e):
        step = super()._settle_step(k, e)
        n = sum(
            1
            for name, value in self.result.states.items()
            if value and name != "RC.buzz.K"
        )
        self.phase_loads.append((n, "W" if e else "E"))
        return step


def phase_schedule(machine):
    """Return one ``(n_W, n_E)`` pair per machine period from the recording."""
    loads = machine.phase_loads
    if len(loads) != 2 * machine.periods:
        raise AssertionError(
            f"{len(loads)} phase solves for {machine.periods} periods"
        )
    schedule = []
    for k in range(0, len(loads), 2):
        (n_w, phase_w), (n_e, phase_e) = loads[k], loads[k + 1]
        if (phase_w, phase_e) != ("W", "E"):
            raise AssertionError(
                f"period {k // 2}: phases {phase_w}/{phase_e}, want W/E"
            )
        schedule.append((n_w, n_e))
    return schedule


def run_coupled(program, supply=None, periods=None):
    """Solve one program and integrate the coupled clock over it.

    Returns ``(machine, schedule, coupled_periods, trace)`` where ``periods``
    are the durations of the machine's periods under the loaded supply.
    """
    supply = supply or Supply()
    if periods is None:
        periods = measured_periods(Params(), 64)[0]

    machine = CoupledMachine(program)
    machine.reset()
    trace = machine.run_analog(periods)
    schedule = phase_schedule(machine)
    coupled = integrate_coupled(schedule, supply)
    if len(coupled) != machine.periods:
        raise AssertionError(
            f"program {program}: {len(coupled)} coupled periods for "
            f"{machine.periods} machine periods"
        )
    return machine, schedule, coupled, trace


# ---------------------------------------------------------------------------
# Checks
# ---------------------------------------------------------------------------


def _check_machine(machine, program, expected, expected_out, expected_carry,
                   expected_c):
    """Trace, final state and construction checks for one solved machine."""
    if machine.trace != expected:
        raise AssertionError(
            f"program {program} trace differs:\n"
            f"  relay:  {machine.trace}\n  python: {expected}"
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

    # Only RESET is ever driven; the datapath and clock are relay-wired.
    drivers = set(machine.circuit.drivers)
    if drivers != set(BOOT_NODES):
        raise AssertionError(
            f"program {program}: drivers {sorted(drivers)}, "
            f"want only {list(BOOT_NODES)}"
        )
    for name in ("A", "C"):
        d_nodes, load, _q = machine.regs[name]
        if set(d_nodes) & drivers or load in drivers:
            raise AssertionError(
                f"program {program}: register {name} steered from Python"
            )
    if machine.step_node in drivers:
        raise AssertionError(f"program {program}: clock node driven from Python")
    check_bank(machine)


def _mean(periods):
    return sum(periods) / len(periods)


def run_tests():
    baseline = analyze(Params()).period
    supply = Supply(Rs=RS_DEFAULT)
    nominal = measured_periods(Params(), 64)[0]

    results = {}
    for program in PROGRAMS:
        machine, schedule, coupled, trace = run_coupled(program, supply, nominal)
        expected, expected_out, expected_carry, expected_c = emulate(program)
        _check_machine(
            machine, program, expected, expected_out, expected_carry, expected_c
        )

        # Feedback closure: the coupled periods must reproduce the same
        # machine schedule and trace (the schedule is timing independent).
        again = CoupledMachine(program)
        again.reset()
        trace_again = again.run_analog(coupled)
        if trace_again != expected:
            raise AssertionError(f"program {program}: coupled trace differs")
        if phase_schedule(again) != schedule:
            raise AssertionError(
                f"program {program}: coupled periods changed the phase schedule"
            )
        results[program] = (coupled, machine)

    # Reset from arbitrary injected latch states returns to PC=0, A=C=0.
    probe = RomPcSelectorMachine(1)
    checked = 0
    for value in (1, 7, 42, 1234, 99991, 305419896, 271828182, 161803398):
        probe.assert_reset(_inject_seed(probe, value))
        checked += 1
    if checked != 8:
        raise AssertionError(f"checked {checked} injected states, want 8")

    # -- R sweep on program 1: loading must lengthen the period --------------
    schedule_1 = phase_schedule(results[1][1])
    sweep = {}
    for rs in RS_SWEEP:
        try:
            sweep[rs] = integrate_coupled(schedule_1, Supply(Rs=rs))
        except NoOscillation as exc:
            raise AssertionError(f"Rs={rs}: no oscillation ({exc})") from None
    sweep_means = {rs: _mean(per) for rs, per in sweep.items()}
    if abs(sweep_means[0.0] - baseline) > 0.001 * baseline:
        raise AssertionError(
            f"Rs=0 gives {sweep_means[0.0] * 1e3:.4f} ms, baseline "
            f"{baseline * 1e3:.4f} ms: the uncoupled limit was not reproduced"
        )
    if not (sweep_means[0.0] < sweep_means[5.0] < sweep_means[20.0]):
        raise AssertionError(f"R sweep is not monotone: {sweep_means}")

    # -- report --------------------------------------------------------------
    for program in PROGRAMS:
        print(f"PROGRAM {program} MATCH")
    print("NO SEEDS")
    print("RESET OK")
    print("DIRECT DATAPATH")
    for program in PROGRAMS:
        coupled = results[program][0]
        print(f"PERIOD PROGRAM {program} {_mean(coupled) * 1e3:.4f} ms")
    print(f"BASELINE {baseline * 1e3:.4f} ms")

    total_time = sum(sum(per) for per, _ in results.values())
    total_periods = sum(len(per) for per, _ in results.values())
    aggregate = total_time / total_periods
    delta = (aggregate - baseline) / baseline * 100.0
    print(f"DELTA {delta:+.4f} percent")

    print()
    print("R sweep (program 1 schedule, Rcoil=%.0f ohm):" % RCOIL)
    for rs in RS_SWEEP:
        mean = sweep_means[rs]
        print(
            f"  Rs={rs:5.1f} ohm  PERIOD {mean * 1e3:8.4f} ms"
            f"  DELTA {(mean - baseline) / baseline * 100.0:+.4f} percent"
            f"  TOTAL {sum(sweep[rs]) * 1e3:8.4f} ms"
        )
    print("COUPLED CLOCK OK")
    return 0


def run_demo(program):
    machine, _schedule, coupled, trace = run_coupled(program, Supply())
    t = 0.0
    for period, (pc, a, c) in enumerate(trace):
        print(f"p{period:02d} t={t * 1e3:9.4f} ms  PC={pc}  A={a:2d} C={c:2d}")
        t += coupled[period]
    print(
        f"mean period {_mean(coupled) * 1e3:.4f} ms"
        f"  total {t * 1e3:.4f} ms"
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
