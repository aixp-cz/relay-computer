#!/usr/bin/env python3
"""Buzzer-clocked relay computer with a no-seed RESET / start chain.

``relay_computer.py`` was the last machine in this series without a reset
line: it powered on from latch seeds (the ring's LDI token and C = 5).  This
module adds the contact-level reset line from ``reset_machine.py`` to that
same machine:

* one RESET relay whose NC contact sits in the coil supply of *every*
  memory latch (ring K/M cells, A/C register bits, shadow register and carry
  latch), so asserting RESET forces all of them to 0;
* a start chain (RESET released AND the ring is empty) that sets the LDI
  token when RESET is released, so the ring deterministically starts in its
  first state;
* the discrete buzzer clock, edge detector and phase inverter are the ones
  from ``relay_computer.py`` -- STEP and PHASE stay relay nodes.

Program
-------
The original multiply program from ``machine.multiply_program`` is used
(``LDI 0; ADD 3; DEC C; JNZ C,1; OUT; HLT``).  Its C = 5 preload is not
seeded: the LDI micro-op itself loads C = 5 (the C LOAD line is extended to
LDI and the C D inputs for the bits of 5 are wired to VCC during LDI).  So
the machine powers on with no latch seeds and the program sets up its own
start state.  ``machine.emulate`` on the same program is the reference
trace.

Reset target
------------
While RESET is held every memory latch, C included, is 0.  On release the
start chain sets LDI; the clock rests in phase W, so the same settle
executes the LDI instruction, leaving ``LDI`` with A = 0 and C = 5 (the
program's own preload).  RESET is asserted with the buzzer at rest (K and E
released); that is a clock phase, not a latch seed.

Only the standard library is used.  Run from the repository root:

    python relay/reset_relay_computer.py --test
    python relay/reset_relay_computer.py --run
"""

from __future__ import annotations

import argparse

from clock import DROP_OUT, PULL_IN, measure_period
from machine import emulate, multiply_program
from relay import GND, VCC
from relay_computer import RelayComputer
from reset_machine import d_latch_reset, sr_latch_reset
from sequencer import PROGRAM_PC, STATES

C_PRELOAD = 5  # the multiply program's counter value, loaded by LDI


class ResetRelayComputer(RelayComputer):
    """RelayComputer with a RESET relay in every latch and a start chain.

    The clock (buzzer, edge detector, phase inverter), the one-hot ring and
    the relay-wired two-phase datapath are inherited unchanged.  Only the
    memory cells are rebuilt with the reset contact and the LDI preload is
    added to the datapath.
    """

    def __init__(self):
        super().__init__()
        # RelaySequencer *owns* an AccumulatorMachine instead of inheriting
        # from it, so the A/C register cells were built before this class
        # could see them.  Rebuild them on the same nodes with a reset
        # contact in each latch supply.
        self._rebuild_registers()
        self._build_start()

    # -- construction helpers ------------------------------------------------

    def _ensure_reset(self):
        """Create the shared RESET relay on first use (during construction)."""
        if getattr(self, "rst_relay", None) is None:
            self.reset_node = "RC.RESET"
            self.circuit.use(self.reset_node)
            self.rst_relay = self.circuit.add_relay("RC.RST", self.reset_node, GND)

    def _rebuild_registers(self):
        """Replace the A/C register cells with reset-capable copies.

        ``AccumulatorMachine`` built them before this subclass existed.  The
        relay names, the D/LOAD/Q nodes and therefore every contact the
        datapath wired to them stay identical; only a RESET NC contact is
        added to each latch's coil supply.
        """
        prefixes = ("Areg.", "Creg.")
        self.circuit.relays = [
            relay
            for relay in self.circuit.relays
            if not relay.name.startswith(prefixes)
        ]
        for name in ("A", "C"):
            d_nodes, load, q_nodes = self.machine.regs[name]
            for i, (d, q) in enumerate(zip(d_nodes, q_nodes)):
                d_latch_reset(
                    self.circuit, d, load, q, f"{name}reg.bit{i}", self.rst_relay
                )

    def _sr_cell(self, prefix):
        """RelaySequencer._sr_cell(), but the latch supply goes through RESET."""
        self._ensure_reset()
        s, r, q = f"{prefix}.s", f"{prefix}.r", f"{prefix}.q"
        self.circuit.use(s, r, q)
        sr_latch_reset(self.circuit, s, r, q, prefix, self.rst_relay)
        relay = next(rel for rel in self.circuit.relays if rel.name == f"{prefix}.K")
        return relay, s, r

    def _build_shadow(self):
        """5-bit shadow register, resettable (same wiring as FullMachine)."""
        for i, sum_node in enumerate(self.machine.s_nodes):
            d_latch_reset(
                self.circuit,
                sum_node,
                self.shadow_load,
                self.shadow_q[i],
                f"FM.SH{i}",
                self.rst_relay,
            )
        d_latch_reset(
            self.circuit,
            self.machine.cout,
            self.shadow_load,
            self.shadow_carry_q,
            "FM.SHcarry",
            self.rst_relay,
        )

        self.phase_relay.contact("NC", VCC, self.shadow_load)
        self.phase_relay.contact("NO", self.shadow_load, GND)

    def _build_carry(self):
        """Carry latch, resettable (same wiring as FullMachine)."""
        d_latch_reset(
            self.circuit,
            self.shadow_carry_q,
            self.carry_load,
            self.carry_q,
            "FM.CARRY",
            self.rst_relay,
        )
        k_add = self.k_relays["ADD"]
        mid = self.circuit.new_node("FM.CARRY_LOAD.mid")
        self.circuit.use(mid)
        self.phase_relay.contact("NO", VCC, mid)
        k_add.contact("NO", mid, self.carry_load)
        self.phase_relay.contact("NC", self.carry_load, GND)
        k_add.contact("NC", self.carry_load, GND)

    def _build_datapath(self):
        """FullMachine._build_datapath() plus the LDI preload of C = 5."""
        k_add = self.k_relays["ADD"]
        k_dec = self.k_relays["DEC"]
        k_ldi = self.k_relays["LDI"]

        # Adder A input: A.q for ADD, C.q for DEC, GND otherwise.
        for i, node in enumerate(self.machine.a_nodes):
            a_q = self.machine.regs["A"][2][i]
            c_q = self.machine.regs["C"][2][i]
            mid = self.circuit.new_node(f"FM.AIN{i}.mid")
            k_add.contact("NO", a_q, node)
            k_dec.contact("NO", c_q, node)
            k_add.contact("NC", node, mid)
            k_dec.contact("NC", mid, GND)

        # Adder B input: 3 for ADD, 15 for DEC, GND otherwise.
        for i, node in enumerate(self.machine.b_nodes):
            add_level = VCC if (3 >> i) & 1 else GND
            mid = self.circuit.new_node(f"FM.BIN{i}.mid")
            k_add.contact("NO", add_level, node)
            k_dec.contact("NO", VCC, node)
            k_add.contact("NC", node, mid)
            k_dec.contact("NC", mid, GND)

        # Carry in: the carry latch for ADD, GND otherwise (DEC uses 0).
        k_add.contact("NO", self.carry_q, self.machine.cin)
        k_add.contact("NC", self.machine.cin, GND)

        # A D input: shadow sum for ADD, GND for LDI.
        for i, d_node in enumerate(self.machine.regs["A"][0]):
            k_add.contact("NO", self.shadow_q[i], d_node)
            k_ldi.contact("NO", GND, d_node)

        # C D input: shadow sum for DEC; the constant 5 for LDI (the
        # program's own preload -- released D inputs read as 0).
        for i, d_node in enumerate(self.machine.regs["C"][0]):
            k_dec.contact("NO", self.shadow_q[i], d_node)
            if (C_PRELOAD >> i) & 1:
                k_ldi.contact("NO", VCC, d_node)

    def _build_load_gating(self):
        """A/C LOAD = the state line AND phase W; C also loads during LDI."""
        a_load = self.machine.regs["A"][1]
        self.phase_relay.contact("NO", "SEQ.A_LOAD", a_load)
        self.phase_relay.contact("NC", a_load, GND)

        # C_LOAD = DEC or LDI (a proper OR: series pull-down, parallel pull-up).
        c_load = self.machine.regs["C"][1]
        node = "RC.C_LOAD"
        self.circuit.use(node)
        k_dec = self.k_relays["DEC"]
        k_ldi = self.k_relays["LDI"]
        k_dec.contact("NO", VCC, node)
        k_ldi.contact("NO", VCC, node)
        mid = self.circuit.new_node("RC.C_LOAD.mid")
        k_dec.contact("NC", node, mid)
        k_ldi.contact("NC", mid, GND)

        self.phase_relay.contact("NO", node, c_load)
        self.phase_relay.contact("NC", c_load, GND)

    def _build_start(self):
        """Start = RESET released AND the ring is empty -> set the LDI token.

        Same chain as ``ResetMachine._build_start``: the LDI K.NC contact
        opens as soon as the token is set, so the start pulse self-clears.
        """
        mid = "RC.START.mid"
        self.circuit.use(mid)
        self.rst_relay.contact("NC", VCC, mid)

        previous = mid
        for i, name in enumerate(STATES):
            if i == len(STATES) - 1:
                nxt = self.k_sr["LDI"][0]
            else:
                nxt = f"RC.START.mid{i}"
            self.circuit.use(nxt)
            self.k_relays[name].contact("NC", previous, nxt)
            previous = nxt

    # -- memory / reset ------------------------------------------------------

    def memory_relays(self):
        """Every latch the RESET line must clear."""
        names = []
        for name in STATES:
            names.append(f"SEQ.K.{name}.K")
            names.append(f"SEQ.M.{name}.K")
        for reg in ("A", "C"):
            for i in range(4):
                names.append(f"{reg}reg.bit{i}.latch.K")
        for i in range(4):
            names.append(f"FM.SH{i}.latch.K")
        names.append("FM.SHcarry.latch.K")
        names.append("FM.CARRY.latch.K")
        return names

    def reset(self, seed=None):
        """Hold RESET, settle, release, settle.  Returns the start state."""
        self.k = False
        self.e = False
        self.circuit.drive(self.reset_node, 1)
        self._settle_clock(seed=seed)

        still_set = [n for n in self.memory_relays() if self.result.states[n]]
        if still_set:
            raise AssertionError(f"RESET did not clear latches: {still_set}")
        active = [n for n in STATES if self.result.states[f"SEQ.K.{n}.K"]]
        if active:
            raise AssertionError(f"RESET left the ring at {active}")

        self.circuit.drive(self.reset_node, 0)
        self._settle_clock()

        state = self._state()
        if state != "LDI":
            raise AssertionError(f"ring restarted in {state}, want LDI")
        if self.machine.read_register("A") != 0:
            raise AssertionError("A did not restart at 0")
        if self.machine.read_register("C") != C_PRELOAD:
            raise AssertionError(
                f"C restarted at {self.machine.read_register('C')}, "
                f"want the LDI preload {C_PRELOAD}"
            )
        return state


# ---------------------------------------------------------------------------
# Checks and demo
# ---------------------------------------------------------------------------


def _inject_seed(machine, value):
    """A deterministic, arbitrary (not necessarily legal) latch state."""
    v = value

    def nxt():
        nonlocal v
        v = (v * 1103515245 + 12345) & 0x7FFFFFFF
        return v

    return {name: bool(nxt() & 1) for name in machine.memory_relays()}


def test_reset_from_arbitrary():
    machine = ResetRelayComputer()
    checked = 0
    for value in (1, 7, 42, 1234, 99991, 305419896, 271828182, 161803398):
        machine.reset(_inject_seed(machine, value))
        checked += 1
    if checked < 8:
        raise AssertionError(f"only {checked} arbitrary states checked")
    print(f"RESET OK ({checked} arbitrary states)")


def test_no_seeds_and_program():
    machine = ResetRelayComputer()
    # Construction builds relays only: no driver, no solved state, no seed.
    if machine.circuit.drivers:
        raise AssertionError(
            f"construction already drives nodes: {sorted(machine.circuit.drivers)}"
        )
    if machine.result is not None:
        raise AssertionError("construction already solved/seeded the circuit")
    machine.reset()  # no seed is passed anywhere
    print("NO SEEDS")

    program, init_c = multiply_program()
    trace = machine.run()

    final_a = machine.machine.read_register("A")
    final_c = machine.machine.read_register("C")
    if not (final_a == 15 and final_c == 0 and machine.out == 15):
        raise AssertionError(
            f"final A={final_a} C={final_c} OUT={machine.out}, expected 15/0/15"
        )
    print(f"RELAY COMPUTER RESET OK {final_a}")

    expected = [
        (PROGRAM_PC[pc], a, c) for pc, _text, a, c in emulate(program, init_c)[1]
    ]
    mine = [(state, a, c) for state, a, c, _ in trace]
    if mine != expected:
        raise AssertionError(
            f"control trace differs:\n  relay:  {mine}\n  python: {expected}"
        )
    print("TRACE MATCH")

    period, _ = measure_period()
    if period != PULL_IN + DROP_OUT:
        raise AssertionError(f"buzzer period {period} != {PULL_IN + DROP_OUT}")
    print(f"BUZZER PERIOD {period}")
    print(f"PERIODS TO HLT {machine.periods}")
    print(f"TOTAL RELAYS {len(machine.circuit.relays)}")
    return machine


def run_tests():
    test_reset_from_arbitrary()
    test_no_seeds_and_program()
    return 0


def run_demo():
    machine = ResetRelayComputer()
    machine.reset()
    machine.run(verbose=True)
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
