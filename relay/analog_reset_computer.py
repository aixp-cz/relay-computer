#!/usr/bin/env python3
"""Reset-line machine clocked by the analog relay buzzer.

This module merges the two verified lines of the repository:

* ``reset_machine.py`` -- one RESET relay whose NC contact sits in the coil
  supply of every state/register latch, a start chain that sets the first
  state when RESET is released and the ring is empty, and a count-up program
  (C starts at 0, a contact chain detects C == 5).  No latch is seeded.
* ``analog_computer.py`` / ``analog_clock.py`` -- the clock is the physical
  relay buzzer model (RL coil, spring-loaded armature, hysteretic NC contact,
  integrated with dt = 1e-5 s).  The interpolated NC-opening time of each
  period is the STEP event.

The merged machine boots from RESET alone, then advances one analog period
per instruction period: phase E (STEP = 1, the NC opening) moves the ring
token, phase W (STEP = 0) lets the master bank load the next state.  The
datapath routing (register D inputs and LOAD lines) is still driven by
Python, exactly the simplification ``reset_machine.py`` already documents;
the clock, the ring, the reset line and the C == 5 compare are relay logic.

Only the Python standard library is used.  Run from the repository root:

    python relay/analog_reset_computer.py --test
    python relay/analog_reset_computer.py --run
"""

from __future__ import annotations

import argparse
from dataclasses import replace

from analog_clock import Params, analyze
from analog_computer import SWEEP_R, measured_periods
from clocked_counter import solve_frozen
from machine import _bit
from relay import GND, VCC
from reset_machine import ResetMachine, _inject_seed, emulate


# ---------------------------------------------------------------------------
# The merged machine
# ---------------------------------------------------------------------------


class AnalogResetComputer(ResetMachine):
    """``ResetMachine`` whose STEP pulse comes from the analog relay clock.

    The clock is the same contact edge detector used by ``RelayComputer``:

        VCC - buzz.K.NO - mid - edge.E.NC - STEP      (STEP = K and not E)
        STEP - edge.E.NO - GND,  STEP - buzz.K.NC - GND

    ``buzz.K`` and ``edge.E`` are frozen at the state the analog clock gives
    them for the current phase, so the STEP level is physically determined
    and never driven from Python.
    """

    def __init__(self):
        super().__init__()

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
            raise AssertionError(f"analog reset machine {kind}")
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

        # Phase E: the NC opening event.  The ring copies master -> slave.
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
                f"p{period:02d} t={t * 1e3:9.4f} ms  {state:<4} A={a:2d} C={c:2d}"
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
        self._execute(state)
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
            self._execute(state)
            self.times.append(t_open)
            self._record(period, t_open, verbose)

        self.periods = period + 1
        self.total_time = t
        return self.trace


# ---------------------------------------------------------------------------
# Checks and demo
# ---------------------------------------------------------------------------


def _period_sets(count=32):
    base = Params()
    return {R: measured_periods(replace(base, R=R), count)[0] for R in SWEEP_R}


def run_tests():
    period_sets = _period_sets()
    periods = period_sets[Params().R]

    # (a) Reset from arbitrary injected latch states returns to the start.
    machine = AnalogResetComputer()
    checked = 0
    for value in (1, 7, 42, 1234, 99991, 305419896, 271828182, 161803398):
        machine.assert_reset(_inject_seed(value))
        checked += 1
    if checked != 8:
        raise AssertionError(f"checked {checked} injected states, want 8")
    print("RESET OK")

    # (b) Boot with NO latch seeds and NO clock driver.
    boot = AnalogResetComputer()
    if boot.circuit.drivers:
        raise AssertionError(
            f"construction already drives nodes: {sorted(boot.circuit.drivers)}"
        )
    if boot.result is not None:
        raise AssertionError("construction already solved/seeded the circuit")
    boot.reset()  # no seed is passed anywhere
    if boot.step_node in boot.circuit.drivers:
        raise AssertionError("the clock node is driven from Python")
    if (
        boot._state() != "LDI"
        or boot.read_register("A") != 0
        or boot.read_register("C") != 0
    ):
        raise AssertionError(
            f"reset gave {boot._state()} A={boot.read_register('A')} "
            f"C={boot.read_register('C')}, want LDI 0/0"
        )
    print("NO SEEDS")

    # (c) Run the count-up 3 * 5 program under the analog clock.
    trace = boot.run_analog(periods)
    final_a = boot.read_register("A")
    final_c = boot.read_register("C")
    # The count-up program ends with C == 5 (it counted 0..5), not 0.
    if not (final_a == 15 and final_c == 5 and boot.out == 15):
        raise AssertionError(
            f"final A={final_a} C={final_c} OUT={boot.out}, expected 15/5/15"
        )
    print(f"ANALOG RESET COMPUTER OK {final_a}")
    print("CLOCK SOURCE ANALOG")

    # The (state, A, C) trace must equal the plain-Python count-up emulation.
    expected, expected_out = emulate()
    mine = [(state, a, c) for state, a, c in trace]
    if expected_out != 15 or mine != expected:
        raise AssertionError(
            f"control trace differs:\n  analog: {mine}\n  python: {expected}"
        )
    print("TRACE MATCH")

    # (d) Total time = periods * analog period.
    if boot.periods != len(trace):
        raise AssertionError(f"{boot.periods} periods for {len(trace)} trace rows")
    if abs(boot.total_time - sum(periods[: boot.periods])) > 1e-12:
        raise AssertionError("total time is not the sum of the analog periods")
    mean = boot.total_time / boot.periods
    ref = analyze(Params())
    if abs(mean - ref.period) > 0.02 * ref.period:
        raise AssertionError(
            f"analog period {mean * 1e3:.4f} ms != analyze() "
            f"{ref.period * 1e3:.4f} ms"
        )
    print(f"PERIOD {mean * 1e3:.4f} ms")
    print(f"PERIODS TO HLT {boot.periods}")
    print(f"TOTAL TIME {boot.total_time * 1e3:.4f} ms")

    # (e) The physical clock still drives the machine: same instruction
    # sequence, different total time when the coil resistance changes.
    print()
    print("R sweep (same machine and periods, only the physical clock changes):")
    totals = {}
    for R in SWEEP_R:
        total_r = sum(period_sets[R][: boot.periods])
        totals[R] = total_r
        print(
            f"  R={R:5.1f} ohm  PERIOD {total_r / boot.periods * 1e3:8.4f} ms"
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


def run_demo():
    periods, _ = measured_periods(Params(), 32)
    machine = AnalogResetComputer()
    machine.reset()
    machine.run_analog(periods, verbose=True)
    print(f"3 * 5 = {machine.out}")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--test", action="store_true", help="run the checks")
    group.add_argument("--run", action="store_true", help="trace 3 * 5 by period")
    args = parser.parse_args(argv)

    if args.test:
        return run_tests()
    return run_demo()


if __name__ == "__main__":
    raise SystemExit(main())
