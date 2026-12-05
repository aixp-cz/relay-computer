#!/usr/bin/env python3
"""Real-ROM relay machine clocked by the analog relay buzzer.

This module merges two verified lines of the repository:

* ``rom_machine.py`` -- the ring (LDI_A -> LDI_C -> ALU -> INC -> BRANCH ->
  (ALU | OUT) -> HLT), a 315-cell relay instruction ROM (7 addresses x 15
  word bits x 3 banks), P0/P1 program-bank select, and the no-seed
  RESET/start chain (RESET's NC contact in every latch coil; on release the
  empty ring sets the LDI_A token).
* ``analog_reset_computer.py`` / ``unified_analog_machine.py`` /
  ``analog_clock.py`` -- the physical relay buzzer as clock: RL coil,
  spring-loaded armature, hysteretic NC contact, integrated with
  dt = 1e-5 s.  The interpolated NC-opening crossing time of each period is
  the STEP event.  One analog period is one machine period: phase E
  (STEP = 1, the NC opening) moves the ring token, phase W (STEP = 0) lets
  the master bank load the next state.

Nothing is seeded: the machine is built from relays only, RESET is asserted
with no latch state supplied, and the start chain boots the ring.  The clock
node is never driven from Python -- the STEP level comes from the frozen
buzzer/edge contacts.

Only the Python standard library is used.  Run from the repository root:

    python relay/rom_analog_machine.py --test
    python relay/rom_analog_machine.py --run 1
    python relay/rom_analog_machine.py --run 2
    python relay/rom_analog_machine.py --run 3
"""

from __future__ import annotations

import argparse
from dataclasses import replace

from analog_clock import Params, analyze
from analog_computer import SWEEP_R, measured_periods
from clocked_counter import solve_frozen
from machine import _bit
from relay import GND, VCC
from rom_machine import PROGRAMS, STATES, RomMachine, emulate

# ---------------------------------------------------------------------------
# The merged machine
# ---------------------------------------------------------------------------


class RomAnalogMachine(RomMachine):
    """``RomMachine`` whose STEP pulse comes from the analog relay clock.

    The clock is the same contact edge detector used by
    ``AnalogResetComputer`` / ``UnifiedAnalogMachine``:

        VCC - buzz.K.NO - mid - edge.E.NC - STEP      (STEP = K and not E)
        STEP - edge.E.NO - GND,  STEP - buzz.K.NC - GND

    ``buzz.K`` and ``edge.E`` are frozen at the state the analog clock gives
    them for the current phase, so the STEP level is physically determined
    and never driven from Python.
    """

    def __init__(self, program):
        super().__init__(program)

        # Clock relays: both coils share RC.K, as in relay_computer.py.
        self.circuit.use("RC.K", "RC.mid")
        self.buzz_relay = self.circuit.add_relay("RC.buzz.K", "RC.K", GND)
        self.edge_relay = self.circuit.add_relay("RC.edge.E", "RC.K", GND)

        self.buzz_relay.contact("NO", VCC, "RC.mid")
        self.edge_relay.contact("NC", "RC.mid", self.step_node)
        self.edge_relay.contact("NO", self.step_node, GND)
        self.buzz_relay.contact("NC", self.step_node, GND)

        # Frozen clock state.  At rest K = E = 0: STEP is pulled to GND.
        self.k = False
        self.e = False
        self.pulses = 0
        self.trace = []
        self.times = []
        self.periods = 0
        self.total_time = 0.0

    # -- solving -------------------------------------------------------------

    def settle(self, seed=None):
        """Solve with the clock relays frozen at the current phase."""
        if seed is None and self.result is not None:
            seed = self.result.states
        frozen = {"RC.buzz.K": self.k, "RC.edge.E": self.e}
        result = solve_frozen(self.circuit, seed=seed, frozen=frozen)
        if not result.converged:
            kind = "oscillated" if result.oscillated else "did not converge"
            raise AssertionError(f"ROM analog machine {kind}")
        self.result = result
        return result

    # -- one analog period ---------------------------------------------------

    def _settle_step(self, k, e):
        """Freeze the clock relays at (K, E) and solve; return the STEP level."""
        self.k = bool(k)
        self.e = bool(e)
        self.settle()

        step = _bit(self.result, self.step_node)
        expected = 1 if (k and not e) else 0
        if step != expected:
            raise AssertionError(
                f"edge detector: STEP={step}, expected {expected} (K={k}, E={e})"
            )
        return step

    def _period(self):
        """One analog period: phase E (STEP=1) then phase W (STEP=0)."""
        a_before = self.read_register("A")
        c_before = self.read_register("C")

        # Phase E: the NC opening event.  The ring copies master -> slave and
        # the registers must hold.
        if self._settle_step(True, False) != 1:
            raise AssertionError("analog STEP event did not assert STEP")
        a_now = self.read_register("A")
        c_now = self.read_register("C")
        if (a_now, c_now) != (a_before, c_before):
            raise AssertionError(
                f"phase E changed registers: "
                f"{(a_before, c_before)} -> {(a_now, c_now)}"
            )
        self.pulses += 1

        # Phase W: the rest of the period.  The master bank loads the next state.
        if self._settle_step(True, True) != 0:
            raise AssertionError("phase W did not release STEP")

    # -- running -------------------------------------------------------------

    def _record(self, period, t, verbose=False):
        state = self._state()
        a = self.read_register("A")
        c = self.read_register("C")
        self.trace.append((state, a, c))
        if state == "OUT":
            self.out = a
        if verbose:
            print(
                f"p{period:02d} t={t * 1e3:9.4f} ms  {state:<6} A={a:2d} C={c:2d}"
            )
        return state

    def run_analog(self, periods, verbose=False):
        """Run until HLT, one analog period per instruction period.

        ``periods[i]`` is the duration of period i.  Row 0 is the state after
        reset (time 0); row i starts at the interpolated NC-opening time of
        period i.  Total time is the sum of the first ``self.periods`` periods.
        """
        if not periods:
            raise ValueError("need at least one analog period")

        self.trace = []
        self.times = []
        self.out = None
        self.pulses = 0

        period = 0
        state = self._state()
        self._execute()
        self._record(period, 0.0, verbose)

        t = periods[0]
        while state != "HLT":
            if period + 1 >= len(periods):
                raise AssertionError(
                    f"analog period supply exhausted after {period + 1} periods"
                )
            t_open = t
            self._period()
            t += periods[period + 1]
            period += 1
            state = self._state()
            self._execute()
            self.times.append(t_open)
            self._record(period, t_open, verbose)

        self.periods = period + 1
        self.total_time = t
        return self.trace


# ---------------------------------------------------------------------------
# Period supply
# ---------------------------------------------------------------------------


def period_sets(count=64):
    """Per-resistance analog period lists (interpolated NC-opening times)."""
    base = Params()
    return {R: measured_periods(replace(base, R=R), count)[0] for R in SWEEP_R}


def _inject_seed(value):
    """A deterministic, arbitrary (not necessarily legal) ROM latch state."""
    v = value

    def nxt():
        nonlocal v
        v = (v * 1103515245 + 12345) & 0x7FFFFFFF
        return v

    names = RomAnalogMachine(1).memory_relays()
    return {name: bool(nxt() & 1) for name in names}


# ---------------------------------------------------------------------------
# Checks and demo
# ---------------------------------------------------------------------------


def check_program(program, periods):
    machine = RomAnalogMachine(program)
    # Construction builds relays only: no driver, no solved state, no seed.
    if machine.circuit.drivers:
        raise AssertionError(
            f"construction already drives nodes: {sorted(machine.circuit.drivers)}"
        )
    if machine.result is not None:
        raise AssertionError("construction already solved/seeded the circuit")

    machine.reset()  # no seed is passed anywhere
    if machine.step_node in machine.circuit.drivers:
        raise AssertionError("the clock node is driven from Python")

    trace = machine.run_analog(periods)

    final_a = machine.read_register("A")
    expected, expected_out = emulate(program)
    if trace != expected:
        raise AssertionError(
            f"program {program} trace differs:\n"
            f"  relay:  {trace}\n  python: {expected}"
        )
    if final_a != expected_out or machine.out != expected_out:
        raise AssertionError(
            f"program {program}: final A={final_a} OUT={machine.out}, "
            f"want {expected_out}"
        )

    # Total time is the sum of the analog periods actually consumed.
    if machine.periods != len(trace):
        raise AssertionError(f"{machine.periods} periods for {len(trace)} trace rows")
    if abs(machine.total_time - sum(periods[: machine.periods])) > 1e-12:
        raise AssertionError("total time is not the sum of the analog periods")

    ref = analyze(Params())
    mean = machine.total_time / machine.periods
    if abs(mean - ref.period) > 0.02 * ref.period:
        raise AssertionError(
            f"analog period {mean * 1e3:.4f} ms != analyze() "
            f"{ref.period * 1e3:.4f} ms"
        )
    return machine


def run_tests():
    sets = period_sets()
    periods = sets[Params().R]

    # (a) Reset from arbitrary injected latch states returns to the start.
    probe = RomAnalogMachine(1)
    checked = 0
    for value in (1, 7, 42, 1234, 99991, 305419896, 271828182, 161803398):
        probe.assert_reset(_inject_seed(value))
        checked += 1
    if checked != 8:
        raise AssertionError(f"checked {checked} injected states, want 8")
    print("RESET OK")

    # (b) Boot all three programs with NO latch seeds under the analog clock.
    machines = {}
    for program in PROGRAMS:
        machines[program] = check_program(program, periods)
        print(f"PROGRAM {program} MATCH")
    print("NO SEEDS")
    print("CLOCK SOURCE ANALOG")
    print("ROM ANALOG OK")

    # (c) Period and per-program timing.
    ref = analyze(Params())
    print(f"PERIOD {ref.period * 1e3:.4f} ms")
    for program in PROGRAMS:
        machine = machines[program]
        print(f"PROGRAM {program} PERIODS {machine.periods}")
        print(f"PROGRAM {program} TIME {machine.total_time * 1e3:.4f} ms")

    # (d) All three runs must have built the same circuit.
    relays = len(machines[1].circuit.relays)
    for program in PROGRAMS:
        if len(machines[program].circuit.relays) != relays:
            raise AssertionError("the programs built different circuits")
    print(f"TOTAL RELAYS {relays}")

    # (e) Same program, same instruction count, different physical clock:
    # total time changes with the coil resistance R.
    print()
    print("R sweep (same machine and periods, only the physical clock changes):")
    multiply = machines[1]
    totals = {}
    for R in SWEEP_R:
        total_r = sum(sets[R][: multiply.periods])
        totals[R] = total_r
        print(
            f"  R={R:5.1f} ohm  PERIOD {total_r / multiply.periods * 1e3:8.4f} ms"
            f"  TOTAL TIME {total_r * 1e3:8.4f} ms"
        )
    if not (totals[50.0] > totals[100.0] > totals[200.0]):
        raise AssertionError(f"R sweep is not monotone: {totals}")
    if abs(totals[50.0] - totals[200.0]) < 0.01 * totals[100.0]:
        raise AssertionError("R=50 and R=200 give (almost) the same total time")
    print(
        f"  R=50 vs R=200: total time differs by"
        f" {(totals[50.0] - totals[200.0]) * 1e3:.4f} ms"
    )
    return 0


def run_demo(program):
    periods = measured_periods(Params(), 64)[0]
    machine = RomAnalogMachine(program)
    machine.reset()
    machine.run_analog(periods, verbose=True)
    spec = PROGRAMS[program]
    print(f"{spec['name']} {spec['result']} = {machine.out}")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--test", action="store_true", help="run all three programs")
    group.add_argument(
        "--run", type=int, choices=tuple(PROGRAMS), help="trace one program"
    )
    args = parser.parse_args(argv)

    if args.test:
        return run_tests()
    return run_demo(args.run)


if __name__ == "__main__":
    raise SystemExit(main())
