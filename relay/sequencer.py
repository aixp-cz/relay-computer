#!/usr/bin/env python3
"""Relay-based hardwired sequencer for the 4-bit accumulator machine.

The Python clock applies one STEP pulse per instruction.  The state ring,
the JNZ branch and the control-line decode are relay coils and contacts.
The datapath is machine.AccumulatorMachine's relay adder and relay registers;
Python only routes values between them, exactly as machine.py already does.

Run from the repository root:

    python relay/sequencer.py --test
    python relay/sequencer.py --run
"""

from __future__ import annotations

import argparse

from machine import (
    AccumulatorMachine,
    emulate,
    multiply_program,
    run_program,
    solve_from,
    sr_latch,
)
from relay import GND, VCC

STATES = ("LDI", "ADD", "DEC", "JNZ", "OUT", "HLT")
# multiply_program() lists the instructions in exactly this order.
PROGRAM_PC = {0: "LDI", 1: "ADD", 2: "DEC", 3: "JNZ", 4: "OUT", 5: "HLT"}


class RelaySequencer:
    """A one-hot relay state ring driving the accumulator machine.

    Two banks of one-hot SR latches form an edge-triggered ring:

    * K (slave / committed) latches update while STEP is high and hold while
      STEP is low.  They are the visible state.
    * M (master / next) latches update while STEP is low and hold while STEP
      is high.  They hold the next state.

    Because each bank is frozen while the other updates, one STEP pulse moves
    the token exactly one state; there is no cascade through the ring.
    """

    def __init__(self):
        self.machine = AccumulatorMachine()
        self.circuit = self.machine.circuit

        self.step_node = "SEQ.STEP"
        self.circuit.use(self.step_node)
        self.step_relay = self.circuit.add_relay("SEQ.CLK", self.step_node, GND)

        self.carry = 0
        self.out = None
        self.trace = []

        # State relays first, so the next-state logic can use their contacts.
        self.k_relays = {}
        self.k_sr = {}
        for name in STATES:
            relay, s, r = self._sr_cell(f"SEQ.K.{name}")
            self.k_relays[name] = relay
            self.k_sr[name] = (s, r)

        # Combinational next-state relays (LDI is never re-entered).
        self.n_relays = {}
        for name in STATES[1:]:
            node = f"SEQ.N.{name}.coil"
            self.circuit.use(node)
            self.n_relays[name] = self.circuit.add_relay(f"SEQ.N.{name}", node, GND)

        self.m_relays = {}
        self.m_sr = {}
        for name in STATES:
            relay, s, r = self._sr_cell(f"SEQ.M.{name}")
            self.m_relays[name] = relay
            self.m_sr[name] = (s, r)

        self._build_counter_zero()
        self._wire_next()
        self._wire_master()
        self._wire_slave()
        self._build_control()

    # -- construction helpers ------------------------------------------------

    def _sr_cell(self, prefix):
        s, r, q = f"{prefix}.s", f"{prefix}.r", f"{prefix}.q"
        self.circuit.use(s, r, q)
        sr_latch(self.circuit, s, r, q, prefix)
        relay = next(rel for rel in self.circuit.relays if rel.name == f"{prefix}.K")
        return relay, s, r

    def _build_counter_zero(self):
        """CZ is energised exactly when all four C register bits are 0."""
        self.c_bits = [
            self.circuit.add_relay(f"SEQ.CZ.b{i}", q, GND)
            for i, q in enumerate(self.machine.regs["C"][2])
        ]
        node = "SEQ.CZ.coil"
        self.circuit.use(node)
        self.cz = self.circuit.add_relay("SEQ.CZ", node, GND)

        previous = VCC
        for i, sense in enumerate(self.c_bits):
            nxt = node if i == len(self.c_bits) - 1 else f"SEQ.CZ.chain{i}"
            self.circuit.use(nxt)
            sense.contact("NC", previous, nxt)
            previous = nxt

    def _wire_next(self):
        k, n = self.k_relays, self.n_relays

        node = n["ADD"].coil_a
        k["LDI"].contact("NO", VCC, node)
        mid = self.circuit.new_node("SEQ.N.ADD.mid")
        k["JNZ"].contact("NO", VCC, mid)
        self.cz.contact("NC", mid, node)

        k["ADD"].contact("NO", VCC, n["DEC"].coil_a)
        k["DEC"].contact("NO", VCC, n["JNZ"].coil_a)

        node = n["OUT"].coil_a
        mid = self.circuit.new_node("SEQ.N.OUT.mid")
        k["JNZ"].contact("NO", VCC, mid)
        self.cz.contact("NO", mid, node)

        node = n["HLT"].coil_a
        k["OUT"].contact("NO", VCC, node)
        k["HLT"].contact("NO", VCC, node)

    def _wire_master(self):
        """M latches: load N while STEP is low, hold while STEP is high."""
        for name in STATES:
            s, r = self.m_sr[name]
            own = self.n_relays.get(name)
            if own is not None:
                mid = self.circuit.new_node(f"SEQ.M.{name}.set")
                own.contact("NO", VCC, mid)
                self.step_relay.contact("NC", mid, s)

            rmid = self.circuit.new_node(f"SEQ.M.{name}.reset")
            self.step_relay.contact("NC", VCC, rmid)
            for other, relay in self.n_relays.items():
                if other != name:
                    relay.contact("NO", rmid, r)

    def _wire_slave(self):
        """K latches: copy M while STEP is high, hold while STEP is low."""
        for name in STATES:
            s, r = self.k_sr[name]
            m = self.m_relays[name]

            mid = self.circuit.new_node(f"SEQ.K.{name}.set")
            m.contact("NO", VCC, mid)
            self.step_relay.contact("NO", mid, s)

            rmid = self.circuit.new_node(f"SEQ.K.{name}.reset")
            m.contact("NC", VCC, rmid)
            self.step_relay.contact("NO", rmid, r)

    def _buffer(self, relay, node):
        relay.contact("NO", VCC, node)
        relay.contact("NC", node, GND)

    def _build_control(self):
        k = self.k_relays
        for name in STATES:
            node = f"SEQ.CTRL.{name}"
            self.circuit.use(node)
            self._buffer(k[name], node)

        # A_LOAD = LDI or ADD.
        self.circuit.use("SEQ.A_LOAD")
        k["LDI"].contact("NO", VCC, "SEQ.A_LOAD")
        k["ADD"].contact("NO", VCC, "SEQ.A_LOAD")
        mid = self.circuit.new_node("SEQ.A_LOAD.mid")
        k["LDI"].contact("NC", "SEQ.A_LOAD", mid)
        k["ADD"].contact("NC", mid, GND)

        self._buffer(k["DEC"], "SEQ.C_LOAD")
        self._buffer(k["ADD"], "SEQ.ADD_EN")
        self._buffer(k["DEC"], "SEQ.DEC_EN")
        self._buffer(k["HLT"], "SEQ.HALT")
        self._buffer(k["LDI"], "SEQ.LDI_EN")
        self._buffer(k["OUT"], "SEQ.OUT_EN")

    # -- running -------------------------------------------------------------

    def _level(self, node):
        value = self.machine.result.level(node)
        if value not in (0, 1):
            raise AssertionError(f"node {node} has no logic level: {value!r}")
        return value

    def _state(self):
        active = [
            name
            for name in STATES
            if self.machine.result.states[f"SEQ.K.{name}.K"]
        ]
        if len(active) != 1:
            raise AssertionError(f"state ring is not one-hot: {active}")
        return active[0]

    def _control(self):
        return {
            name: self._level(f"SEQ.{name}")
            for name in (
                "LDI_EN",
                "ADD_EN",
                "C_LOAD",
                "DEC_EN",
                "OUT_EN",
                "HALT",
                "A_LOAD",
            )
        }

    def _execute(self):
        ctrl = self._control()
        state = self._state()

        if ctrl["LDI_EN"]:
            self.machine.load("A", 0)
        elif ctrl["ADD_EN"]:
            total, carry = self.machine.adder(
                self.machine.read_register("A"), 3, self.carry
            )
            self.machine.load("A", total)
            self.carry = carry
        elif ctrl["C_LOAD"]:
            total, _ = self.machine.adder(self.machine.read_register("C"), 15, 0)
            self.machine.load("C", total)
        elif ctrl["OUT_EN"]:
            self.out = self.machine.read_register("A")
        elif ctrl["HALT"]:
            pass
        else:
            if state != "JNZ":
                raise AssertionError(f"no control line active in state {state}")

    def _pulse(self):
        self.circuit.drive(self.step_node, 1)
        self.machine._settle()
        self.circuit.drive(self.step_node, 0)
        self.machine._settle()

    def boot(self, init_c):
        self.circuit.drive(self.step_node, 0)
        self.machine.boot(0, init_c)

        # Power-on: the ring has no reset line, so seed the LDI latch once.
        seed = dict(self.machine.result.states)
        seed["SEQ.K.LDI.K"] = True
        result = solve_from(self.circuit, seed)
        if not result.converged:
            raise AssertionError("sequencer did not converge after power-on")
        self.machine.result = result
        self.machine._settle()

    def run(self):
        while True:
            state = self._state()
            self._execute()
            row = (
                state,
                self.machine.read_register("A"),
                self.machine.read_register("C"),
                self.machine.energized_relays(),
            )
            self.trace.append(row)
            if state == "HLT":
                return self.trace
            self._pulse()


# ---------------------------------------------------------------------------
# Checks and demo
# ---------------------------------------------------------------------------


def _expected_trace(program, init_c):
    _, rows = emulate(program, init_c)
    return [(PROGRAM_PC[pc], a, c) for pc, _text, a, c in rows]


def run_tests():
    program, init_c = multiply_program()
    sequencer = RelaySequencer()
    sequencer.boot(init_c)
    trace = sequencer.run()

    final_a = sequencer.machine.read_register("A")
    final_c = sequencer.machine.read_register("C")
    if not (final_a == 15 and final_c == 0 and sequencer.out == 15):
        raise AssertionError(
            f"final A={final_a} C={final_c} OUT={sequencer.out}, expected 15/0/15"
        )
    print(f"SEQUENCER OK {final_a}")

    expected = _expected_trace(program, init_c)
    mine = [(state, a, c) for state, a, c, _ in trace]
    if mine != expected:
        raise AssertionError(f"control trace differs:\n  relay:  {mine}\n  python: {expected}")

    reference = AccumulatorMachine()
    reference.boot(0, init_c)
    _, rows = run_program(reference, program)
    reference_trace = [(PROGRAM_PC[row[0]], row[2], row[3]) for row in rows]
    if reference_trace != expected:
        raise AssertionError("machine.run_program disagrees with emulate")
    if mine != reference_trace:
        raise AssertionError(f"sequencer differs from machine.run_program:\n  {mine}\n  {reference_trace}")
    print("CONTROL MATCH")

    relays = len(sequencer.circuit.relays)
    machine_relays = sequencer.machine.adder_relays + sequencer.machine.register_relays
    print(f"TOTAL RELAYS {relays}")
    print(f"MACHINE RELAYS {machine_relays}  SEQUENCER RELAYS {relays - machine_relays}")


def run_demo():
    program, init_c = multiply_program()
    sequencer = RelaySequencer()
    sequencer.boot(init_c)
    for state, a, c, relays in sequencer.run():
        print(f"{state:<4} A={a:2d} C={c:2d} relays={relays}")
    print(f"3 * 5 = {sequencer.out}")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--test", action="store_true", help="run the sequencer checks")
    group.add_argument("--run", action="store_true", help="trace 3 * 5")
    args = parser.parse_args(argv)

    if args.test:
        run_tests()
        return 0
    return run_demo()


if __name__ == "__main__":
    raise SystemExit(main())
