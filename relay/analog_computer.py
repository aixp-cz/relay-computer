#!/usr/bin/env python3
"""Analog-clocked relay computer: the physical relay buzzer clocks the machine.

``relay_computer.py`` clocks the relay machine with the *discrete-time* buzzer
from ``clock.py`` (fixed pull-in / drop-out tick counts).  Here the same clock
is the continuous-time relay model of ``analog_clock.py``: an RL coil, a
spring-loaded armature and a normally-closed contact with mechanical
hysteresis, integrated with dt = 1e-5 s.

Mapping
-------
One analog period is one machine period:

* the interpolated crossing time of the NC contact *opening*
  (``closed -> open``, i.e. the armature reaching ``x_open``) is the STEP
  event -- it plays the role of the buzzer relay K pulling in;
* that event is phase E (STEP=1, PHASE=0): the adder evaluates into the
  shadow register while A/C are frozen;
* the remainder of the period is phase W (STEP=0, PHASE=1): the shadow is
  committed to A or C.

Both phases are solved with ``RelayComputer._settle_clock`` -- the same
frozen-contact fixed-point machinery as ``relay_computer.py`` -- so the
machine sees exactly the STEP sequence it sees there.  Only the timing source
changed: the period is now a physical quantity of the analog clock.

Honest simplification
---------------------
The analog clock is integrated on its own (it is not electrically loaded by
the machine) and the machine is solved at the two phase instants of each
period.  There is no back-reaction between the two models; the analog clock
supplies the period and the STEP event times, and the machine advances one
two-phase step per period.  This is the documented fallback of the task, not
a hidden approximation.

Only the Python standard library is used.  Run from the repository root:

    python relay/analog_computer.py --test
    python relay/analog_computer.py --run
"""

from __future__ import annotations

import argparse
from dataclasses import replace

from analog_clock import DT, Params, analyze, simulate
from full_machine import _bit
from machine import emulate, multiply_program
from relay_computer import RelayComputer
from sequencer import PROGRAM_PC


# ---------------------------------------------------------------------------
# Analog clock: period and STEP event times from the NC contact waveform
# ---------------------------------------------------------------------------


def opening_times(sim):
    """NC-contact opening events (closed -> open) of an analog run."""
    return [t for (t, frm, to) in sim.transitions if frm and not to]


def measured_periods(params, count, dt=DT, max_time=2.0):
    """Return ``count`` periods between NC openings of the settled limit cycle.

    The last ``count + 1`` openings are used, so the start-up transient is
    already gone.  Each period is the difference of two interpolated crossing
    times produced by ``analog_clock.simulate``.
    """
    if count < 1:
        raise ValueError("count must be positive")

    t_max = 0.05
    while True:
        sim = simulate(params, t_max, dt)
        opens = opening_times(sim)
        if len(opens) >= count + 4 or t_max >= max_time:
            break
        t_max *= 2.0

    if len(opens) < count + 1:
        raise AssertionError(
            f"analog clock: only {len(opens)} NC openings in {t_max:g} s"
        )

    steady = opens[-(count + 1):]
    periods = [b - a for a, b in zip(steady, steady[1:])]
    return periods, steady


# ---------------------------------------------------------------------------
# The machine, clocked by the analog periods
# ---------------------------------------------------------------------------


class AnalogComputer(RelayComputer):
    """``RelayComputer`` whose STEP events come from the analog relay clock.

    Reuses the whole verified machine (ring, decode, datapath, two-phase
    interlock).  Only ``tick``'s discrete buzzer / edge relay is replaced by the
    analog event: each call to ``_period`` performs one E solve and one W solve.
    """

    def _settle_step(self, k, e):
        """Freeze the clock relays at (K, E) and solve; return the STEP level."""
        self.k = bool(k)
        self.e = bool(e)
        self._settle_clock()

        step = _bit(self.result, self.step_node)
        expected = 1 if (k and not e) else 0
        if step != expected:
            raise AssertionError(
                f"edge detector: STEP={step}, expected {expected} (K={k}, E={e})"
            )
        phase = _bit(self.result, self.phase_node)
        if phase != 1 - step:
            raise AssertionError(f"PHASE={phase} is not NOT STEP (STEP={step})")
        shadow_load = _bit(self.result, self.shadow_load)
        if shadow_load != 1 - phase:
            raise AssertionError(
                f"SHADOW_LOAD={shadow_load} does not follow PHASE={phase}"
            )
        return step

    def _period(self):
        """One analog period: phase E (STEP=1) then phase W (STEP=0)."""
        a_before = self.machine.read_register("A")
        c_before = self.machine.read_register("C")

        # Phase E: the NC opening event.  The adder settles into the shadow.
        if self._settle_step(True, False) != 1:
            raise AssertionError("analog STEP event did not assert STEP")
        a_now = self.machine.read_register("A")
        c_now = self.machine.read_register("C")
        if (a_now, c_now) != (a_before, c_before):
            raise AssertionError(
                f"phase E changed registers: "
                f"{(a_before, c_before)} -> {(a_now, c_now)}"
            )
        self.pulses += 1

        # Phase W: the rest of the period.  The shadow is committed.
        if self._settle_step(True, True) != 0:
            raise AssertionError("phase W did not release STEP")

    def run_analog(self, periods, verbose=False):
        """Run until HLT, one analog period per machine period.

        ``periods[i]`` is the duration of period i.  Period 0 is the boot write
        (LDI already committed by ``boot``); every later period starts at the
        interpolated NC-opening time of the analog clock.
        """
        if not periods:
            raise ValueError("need at least one analog period")

        self.trace = []
        self.times = []
        self.out = None

        period = 0
        state = self._record(period)
        self.times.append(0.0)
        if verbose:
            self._print_analog_row(0, 0.0, self.trace[-1], boot=True)

        t = periods[0]  # the boot write occupies the first analog period
        while state != "HLT":
            if period + 1 >= len(periods):
                raise AssertionError(
                    f"analog period supply exhausted after {period + 1} periods"
                )
            t_open = t
            self._period()
            t += periods[period + 1]
            period += 1
            state = self._record(period)
            self.times.append(t_open)
            if verbose:
                self._print_analog_row(period, t_open, self.trace[-1])

        self.periods = period + 1
        self.total_time = t
        return self.trace

    @staticmethod
    def _print_analog_row(period, t, row, boot=False):
        state, a, c, _ = row
        tag = "boot" if boot else ""
        print(
            f"p{period:02d} t={t * 1e3:9.4f} ms  {state:<4} A={a:2d} C={c:2d}  {tag}"
        )


# ---------------------------------------------------------------------------
# Checks and demo
# ---------------------------------------------------------------------------

SWEEP_R = (50.0, 100.0, 200.0)


def _period_sets(count=32):
    base = Params()
    return {R: measured_periods(replace(base, R=R), count)[0] for R in SWEEP_R}


def run_tests():
    program, init_c = multiply_program()
    period_sets = _period_sets()
    periods = period_sets[Params().R]

    ac = AnalogComputer()
    ac.boot(init_c)
    trace = ac.run_analog(periods)

    final_a = ac.machine.read_register("A")
    final_c = ac.machine.read_register("C")
    if not (final_a == 15 and final_c == 0 and ac.out == 15):
        raise AssertionError(
            f"final A={final_a} C={final_c} OUT={ac.out}, expected 15/0/15"
        )
    print(f"ANALOG COMPUTER OK {final_a}")
    print("CLOCK SOURCE ANALOG")

    if ac.periods != len(trace):
        raise AssertionError(
            f"{ac.periods} periods for {len(trace)} trace rows"
        )
    total = ac.total_time
    if abs(total - sum(periods[: ac.periods])) > 1e-12:
        raise AssertionError("total time is not the sum of the analog periods")
    mean = total / ac.periods
    print(f"PERIOD {mean * 1e3:.4f} ms")
    print(f"PERIODS TO HLT {ac.periods}")
    print(f"TOTAL TIME {total * 1e3:.4f} ms")

    # The analog opening period must agree with analog_clock.analyze(), which
    # measures the period between NC *closings* on the settled limit cycle.
    ref = analyze(Params())
    if abs(mean - ref.period) > 0.02 * ref.period:
        raise AssertionError(
            f"analog period {mean * 1e3:.4f} ms != analyze() {ref.period * 1e3:.4f} ms"
        )

    # Exact (state, A, C) trace against the plain-Python model, with C
    # preloaded to 5 by multiply_program() and boot()'s latch seed.
    expected = [
        (PROGRAM_PC[pc], a, c) for pc, _text, a, c in emulate(program, init_c)[1]
    ]
    mine = [(state, a, c) for state, a, c, _ in trace]
    if mine != expected:
        raise AssertionError(
            f"control trace differs:\n  analog: {mine}\n  python: {expected}"
        )
    print("TRACE MATCH")

    # The machine itself must behave exactly as under the discrete buzzer:
    # only the timing source changed.
    rc = RelayComputer()
    rc.boot(init_c)
    rc_trace = [(state, a, c) for state, a, c, _ in rc.run()]
    if rc_trace != mine:
        raise AssertionError(
            f"analog machine differs from relay_computer.py:\n"
            f"  analog: {mine}\n  discrete: {rc_trace}"
        )
    print(f"MATCHES relay_computer.py ({len(mine)} periods)")

    # Timing follows the physics: the same instruction sequence takes a
    # different total time when the coil resistance changes.
    print()
    print("R sweep (same machine, only the physical clock changes):")
    totals = {}
    for R in SWEEP_R:
        mean_r = sum(period_sets[R][: ac.periods]) / ac.periods
        total_r = ac.periods * mean_r
        totals[R] = total_r
        print(
            f"  R={R:5.1f} ohm  PERIOD {mean_r * 1e3:8.4f} ms"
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
    _program, init_c = multiply_program()
    periods, _ = measured_periods(Params(), 32)
    ac = AnalogComputer()
    ac.boot(init_c)
    ac.run_analog(periods, verbose=True)
    print(f"3 * 5 = {ac.out}")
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
