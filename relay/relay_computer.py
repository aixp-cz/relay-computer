#!/usr/bin/env python3
"""Relay computer: the buzzer clocks the whole machine.

This is the final integration.  ``full_machine.py`` still drove two clock
nodes from Python (``SEQ.STEP`` and ``FM.PHASE``).  Here both are relay nodes:

* the buzzer (``clock.Buzzer``) and the contact-level edge detector
  (``clocked_counter``) produce a one-tick STEP pulse per buzzer period;
* STEP drives ``SEQ.STEP`` through the edge-detector contacts;
* an inverter relay derives ``FM.PHASE = NOT STEP``.

So one buzzer period is one instruction: the STEP pulse advances the state
ring and opens phase E (PHASE=0), and the rest of the period is phase W
(PHASE=1) where A/C and the carry latch load.  No clock node is driven from
Python after boot.

Only the standard library is used.  Run from the repository root:

    python relay/relay_computer.py --test
    python relay/relay_computer.py --run
"""

from __future__ import annotations

import argparse

from clock import Buzzer, DROP_OUT, PULL_IN, measure_period
from clocked_counter import (
    EDGE_DROP_OUT,
    EDGE_PULL_IN,
    DelayedRelay,
    solve_frozen,
)
from full_machine import FullMachine, _bit
from machine import emulate, multiply_program
from relay import GND, VCC
from sequencer import PROGRAM_PC


class RelayComputer(FullMachine):
    """FullMachine whose STEP and PHASE are relay nodes clocked by a buzzer.

    Reuses everything from ``FullMachine``: the direct relay datapath, the
    one-hot sequencer ring, the two-phase shadow/carry interlock.  It only
    replaces the two Python clock drivers with contacts.
    """

    def __init__(self):
        super().__init__()

        # Discrete-time clock source (same model as clock.py / clocked_counter).
        self.buzzer = Buzzer(PULL_IN, DROP_OUT)
        self.k = False
        self.edge = DelayedRelay(EDGE_PULL_IN, EDGE_DROP_OUT)
        self.e = False

        # Buzzer relay K and delayed edge relay E, frozen per tick in the solve.
        # Their coils share RC.K; the coil state is supplied by the stepping
        # model, exactly as clocked_counter.py does it.
        self.circuit.use("RC.K", "RC.mid")
        self.buzz_relay = self.circuit.add_relay("RC.buzz.K", "RC.K", GND)
        self.edge_relay = self.circuit.add_relay("RC.edge.E", "RC.K", GND)

        # PULSE = K and not E, with pull-downs:
        #   VCC - K.NO - mid - E.NC - STEP
        #   STEP - E.NO - GND,  STEP - K.NC - GND
        self.buzz_relay.contact("NO", VCC, "RC.mid")
        self.edge_relay.contact("NC", "RC.mid", self.step_node)
        self.edge_relay.contact("NO", self.step_node, GND)
        self.buzz_relay.contact("NC", self.step_node, GND)

        # PHASE = NOT STEP: inverter relay driven by the STEP node.
        self.phase_inv = self.circuit.add_relay("RC.PHASE.K", self.step_node, GND)
        self.phase_inv.contact("NC", VCC, self.phase_node)
        self.phase_inv.contact("NO", self.phase_node, GND)

        self.tick_index = 0
        self.pulses = 0
        self.out = None
        self.trace = []

    # -- clocked solving -----------------------------------------------------

    def _settle_clock(self, seed=None, max_iter=500):
        if seed is None:
            seed = self.result.states if self.result is not None else None
        frozen = {"RC.buzz.K": self.k, "RC.edge.E": self.e}
        result = solve_frozen(
            self.circuit, seed=seed, frozen=frozen, max_iter=max_iter
        )
        if not result.converged:
            kind = "oscillated" if result.oscillated else "did not converge"
            raise AssertionError(f"relay computer {kind}")
        self.result = result
        self.machine.result = result
        return result

    def tick(self):
        """One buzzer tick.  Returns the STEP level seen this tick."""
        k_before = self.k
        e_before = self.e
        a_before = self.machine.read_register("A")
        c_before = self.machine.read_register("C")

        self._settle_clock()

        step = _bit(self.result, self.step_node)
        expected = 1 if (k_before and not e_before) else 0
        if step != expected:
            raise AssertionError(
                f"edge detector: STEP={step}, expected {expected} "
                f"(K={k_before}, E={e_before})"
            )

        phase = _bit(self.result, self.phase_node)
        if phase != 1 - step:
            raise AssertionError(f"PHASE={phase} is not NOT STEP (STEP={step})")
        shadow_load = _bit(self.result, self.shadow_load)
        if shadow_load != 1 - phase:
            raise AssertionError(
                f"SHADOW_LOAD={shadow_load} does not follow PHASE={phase}"
            )

        # E is the STEP pulse: registers must be frozen while the adder
        # settles into the shadow.
        if step:
            a_now = self.machine.read_register("A")
            c_now = self.machine.read_register("C")
            if (a_now, c_now) != (a_before, c_before):
                raise AssertionError(
                    f"phase E changed registers: "
                    f"{(a_before, c_before)} -> {(a_now, c_now)}"
                )
            self.pulses += 1

        # Advance the discrete-time clock devices.
        _, _, _, k_after = self.buzzer.tick()
        self.k = k_after
        self.e = self.edge.tick(1 if k_before else 0)
        self.tick_index += 1
        return step

    # -- boot / run ----------------------------------------------------------

    def boot(self, init_c):
        """Power on with A=0, C=init_c, ring seeded to LDI, clock released.

        Unlike ``FullMachine.boot`` this drives no clock node: STEP and PHASE
        are relay nodes.  The C preset and the LDI token are latch seeds, the
        same kind of power-on preset as ``machine.boot``.
        """
        self.k = False
        self.e = False
        self.result = None
        seed = {"SEQ.K.LDI.K": True}
        for i in range(4):
            if (init_c >> i) & 1:
                seed[f"Creg.bit{i}.latch.K"] = True
        self._settle_clock(seed)
        if self._state() != "LDI":
            raise AssertionError(f"ring did not power on in LDI: {self._state()}")
        if self.machine.read_register("A") != 0:
            raise AssertionError("A did not power on at 0")
        if self.machine.read_register("C") != init_c:
            raise AssertionError(
                f"C powered on at {self.machine.read_register('C')}, want {init_c}"
            )

    def _record(self, period):
        state = self._state()
        a = self.machine.read_register("A")
        c = self.machine.read_register("C")
        relays = self.machine.energized_relays()
        self.trace.append((state, a, c, relays))
        if state == "OUT":
            self.out = a
        return state

    def run(self, verbose=False):
        """Tick under the relay clock until HLT, one row per instruction period."""
        self.trace = []
        self.out = None
        # Period 0: boot left the clock in phase W, which already executed LDI.
        period = 0
        state = self._record(period)
        if verbose:
            self._print_row(period, self.trace[-1])
        recorded = True

        while state != "HLT":
            step = self.tick()
            if step:
                recorded = False
                continue
            if not recorded:
                period += 1
                state = self._record(period)
                if verbose:
                    self._print_row(period, self.trace[-1])
                recorded = True
        self.periods = period + 1
        return self.trace

    @staticmethod
    def _print_row(period, row):
        state, a, c, relays = row
        print(f"p{period:02d} {state:<3} A={a:2d} C={c:2d} relays={relays}")


# ---------------------------------------------------------------------------
# Checks and demo
# ---------------------------------------------------------------------------


def run_tests():
    period, _ = measure_period()
    if period != PULL_IN + DROP_OUT:
        raise AssertionError(f"buzzer period {period} != {PULL_IN + DROP_OUT}")

    program, init_c = multiply_program()
    rc = RelayComputer()
    rc.boot(init_c)
    trace = rc.run()

    final_a = rc.machine.read_register("A")
    final_c = rc.machine.read_register("C")
    if not (final_a == 15 and final_c == 0 and rc.out == 15):
        raise AssertionError(
            f"final A={final_a} C={final_c} OUT={rc.out}, expected 15/0/15"
        )
    print(f"RELAY COMPUTER OK {final_a}")

    # The clock is not driven from Python: STEP and PHASE are relay nodes.
    # Boot/seed nodes: none.  The ring's LDI token and C=5 are latch seeds,
    # and the buzzer / edge relay states are the discrete-time clock model
    # (frozen contacts), not Circuit.drivers.
    if rc.circuit.drivers:
        raise AssertionError(
            f"Python still drives nodes: {sorted(rc.circuit.drivers)}"
        )
    print("CLOCKED BY RELAYS")

    expected = [
        (PROGRAM_PC[pc], a, c) for pc, _text, a, c in emulate(program, init_c)[1]
    ]
    mine = [(state, a, c) for state, a, c, _ in trace]
    if mine != expected:
        raise AssertionError(
            f"control trace differs:\n  relay:  {mine}\n  python: {expected}"
        )

    print(f"BUZZER PERIOD {period}")
    print(f"PERIODS TO HLT {rc.periods}")
    print(f"TOTAL RELAYS {len(rc.circuit.relays)}")
    return 0


def run_demo():
    _program, init_c = multiply_program()
    rc = RelayComputer()
    rc.boot(init_c)
    rc.run(verbose=True)
    print(f"3 * 5 = {rc.out}")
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
