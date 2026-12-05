#!/usr/bin/env python3
"""A second relay program: sum 1..5 = 15 on the same accumulator datapath.

This is the "programmable, not single-purpose" proof.  The datapath is the
verified relay adder and the two 4-bit relay registers from ``machine.py``
(the same ones ``reset_machine.py`` uses).  Only the control ring changes:

    LDI_A   A = 0
    LDI_C   C = 1
    ADD     A = A + C
    INC     C = C + 1
    JNZ6    if C != 6 go to ADD, else go to OUT
    OUT     latch A
    HLT     stop

The C == 6 compare is a relay contact chain, not Python: 6 = 0110, i.e.
C1 . C2 . ~C0 . ~C3.

The state ring is the same one-hot K/M (master/slave) ring as
``sequencer.RelaySequencer`` and ``reset_machine.ResetMachine``, with the
shared RESET line and the no-seed start chain from ``reset_machine.py``.
The clock is a Python STEP pulse (documented), exactly as in
``full_machine.py`` / ``reset_machine.py``.

Only the standard library is used.  Run from the repository root:

    python relay/sum_machine.py --test
    python relay/sum_machine.py --run
"""

from __future__ import annotations

import argparse

from machine import _bit, _bits, _word, solve_from
from relay import GND, VCC, build_adder
from reset_machine import d_latch_reset, sr_latch_reset

STATES = ("LDI_A", "LDI_C", "ADD", "INC", "JNZ6", "OUT", "HLT")


class SumMachine:
    """One-hot K/M ring running the 1..5 sum program on the relay datapath.

    Every K, M and register latch has the RST NC contact in its coil supply.
    While RESET is asserted every memory relay drops to 0; when RESET is
    released a start chain (RESET released AND the ring is empty) sets the
    LDI_A token, so the ring starts deterministically without a seed.
    """

    def __init__(self):
        (
            self.circuit,
            self.a_nodes,
            self.b_nodes,
            self.s_nodes,
            self.cin,
            self.cout,
        ) = build_adder()
        self.adder_relays = len(self.circuit.relays)
        self.result = None
        self.out = None

        # RESET line: one relay whose NC contact is in every latch coil.
        self.reset_node = "RESET"
        self.circuit.use(self.reset_node)
        self.rst_relay = self.circuit.add_relay("SM.RST", self.reset_node, GND)

        # A and C registers, each bit a reset-capable D latch.
        self.regs = {}
        for name in ("A", "C"):
            self._add_register(name)

        # Python STEP pulse (the clock), as in full_machine.py.
        self.step_node = "SM.STEP"
        self.circuit.use(self.step_node)
        self.step_relay = self.circuit.add_relay("SM.CLK", self.step_node, GND)

        # K (visible state) latches.
        self.k_relays = {}
        self.k_sr = {}
        for name in STATES:
            relay, s, r = self._sr_cell(f"SM.K.{name}")
            self.k_relays[name] = relay
            self.k_sr[name] = (s, r)

        # Combinational next-state relays (LDI_A is only entered by start).
        self.n_relays = {}
        for name in STATES[1:]:
            node = f"SM.N.{name}.coil"
            self.circuit.use(node)
            self.n_relays[name] = self.circuit.add_relay(f"SM.N.{name}", node, GND)

        # M (next state) latches.
        self.m_relays = {}
        self.m_sr = {}
        for name in STATES:
            relay, s, r = self._sr_cell(f"SM.M.{name}")
            self.m_relays[name] = relay
            self.m_sr[name] = (s, r)

        self._build_compare6()
        self._wire_next()
        self._wire_master()
        self._wire_slave()
        self._build_start()

    # -- construction helpers ------------------------------------------------

    def _sr_cell(self, prefix):
        s, r, q = f"{prefix}.s", f"{prefix}.r", f"{prefix}.q"
        self.circuit.use(s, r, q)
        sr_latch_reset(self.circuit, s, r, q, prefix, self.rst_relay)
        relay = next(rel for rel in self.circuit.relays if rel.name == f"{prefix}.K")
        return relay, s, r

    def _add_register(self, name):
        d_nodes = [f"{name}.d{i}" for i in range(4)]
        q_nodes = [f"{name}.q{i}" for i in range(4)]
        load = f"{name}.load"
        self.circuit.use(*d_nodes, *q_nodes, load)
        for i, (d, q) in enumerate(zip(d_nodes, q_nodes)):
            d_latch_reset(
                self.circuit, d, load, q, f"{name}reg.bit{i}", self.rst_relay
            )
        self.regs[name] = (d_nodes, load, q_nodes)

    def _build_compare6(self):
        """C6 is energised exactly when C == 6 (binary 0110).

            VCC - C1.NO - m0 - C2.NO - m1 - C0.NC - m2 - C3.NC - C6.coil - GND

        i.e. the relay expression C1 . C2 . ~C0 . ~C3.
        """
        q = self.regs["C"][2]
        self.c_bits = [
            self.circuit.add_relay(f"SM.C6.b{i}", node, GND)
            for i, node in enumerate(q)
        ]
        node = "SM.C6.coil"
        self.circuit.use(node)
        self.c6 = self.circuit.add_relay("SM.C6", node, GND)

        chain = (("NO", 1), ("NO", 2), ("NC", 0), ("NC", 3))
        previous = VCC
        for i, (kind, bit) in enumerate(chain):
            nxt = node if i == len(chain) - 1 else f"SM.C6.mid{i}"
            self.circuit.use(nxt)
            self.c_bits[bit].contact(kind, previous, nxt)
            previous = nxt

    def _wire_next(self):
        k, n = self.k_relays, self.n_relays

        # Straight line: LDI_A -> LDI_C -> ADD -> INC -> JNZ6.
        k["LDI_A"].contact("NO", VCC, n["LDI_C"].coil_a)
        k["LDI_C"].contact("NO", VCC, n["ADD"].coil_a)
        k["ADD"].contact("NO", VCC, n["INC"].coil_a)
        k["INC"].contact("NO", VCC, n["JNZ6"].coil_a)

        # JNZ6: ADD while C != 6, OUT when C == 6.
        node = n["ADD"].coil_a
        mid = self.circuit.new_node("SM.N.ADD.mid")
        k["JNZ6"].contact("NO", VCC, mid)
        self.c6.contact("NC", mid, node)

        mid = self.circuit.new_node("SM.N.OUT.mid")
        k["JNZ6"].contact("NO", VCC, mid)
        self.c6.contact("NO", mid, n["OUT"].coil_a)

        # HLT = OUT or HLT (self-holding), as in reset_machine.
        node = n["HLT"].coil_a
        k["OUT"].contact("NO", VCC, node)
        k["HLT"].contact("NO", VCC, node)

    def _wire_master(self):
        """M latches: load N while STEP is low, hold while STEP is high."""
        for name in STATES:
            s, r = self.m_sr[name]
            own = self.n_relays.get(name)
            if own is not None:
                mid = self.circuit.new_node(f"SM.M.{name}.set")
                own.contact("NO", VCC, mid)
                self.step_relay.contact("NC", mid, s)

            rmid = self.circuit.new_node(f"SM.M.{name}.reset")
            self.step_relay.contact("NC", VCC, rmid)
            for other, relay in self.n_relays.items():
                if other != name:
                    relay.contact("NO", rmid, r)

    def _wire_slave(self):
        """K latches: copy M while STEP is high, hold while STEP is low."""
        for name in STATES:
            s, r = self.k_sr[name]
            m = self.m_relays[name]

            mid = self.circuit.new_node(f"SM.K.{name}.set")
            m.contact("NO", VCC, mid)
            self.step_relay.contact("NO", mid, s)

            rmid = self.circuit.new_node(f"SM.K.{name}.reset")
            m.contact("NC", VCC, rmid)
            self.step_relay.contact("NO", rmid, r)

    def _build_start(self):
        """Start = RESET released AND the ring is empty -> set the LDI_A token.

            VCC - RST.NC - m - K.LDI_A.NC - ... - K.HLT.NC - K.LDI_A.s

        The last K.NC contact opens as soon as LDI_A is set, so the start
        pulse is self-clearing and the ring then runs from its own logic.
        """
        mid = "SM.START.mid"
        self.circuit.use(mid)
        self.rst_relay.contact("NC", VCC, mid)

        previous = mid
        for i, name in enumerate(STATES):
            if i == len(STATES) - 1:
                nxt = self.k_sr["LDI_A"][0]
            else:
                nxt = f"SM.START.mid{i}"
            self.circuit.use(nxt)
            self.k_relays[name].contact("NC", previous, nxt)
            previous = nxt

    # -- solving -------------------------------------------------------------

    def settle(self, seed=None):
        if seed is None and self.result is not None:
            seed = self.result.states
        result = solve_from(self.circuit, seed)
        if not result.converged:
            kind = "oscillated" if result.oscillated else "did not converge"
            raise AssertionError(f"sum machine {kind}")
        self.result = result
        return result

    def memory_relays(self):
        names = []
        for name in STATES:
            names.append(f"SM.K.{name}.K")
            names.append(f"SM.M.{name}.K")
        for reg in ("A", "C"):
            for i in range(4):
                names.append(f"{reg}reg.bit{i}.latch.K")
        return names

    def assert_reset(self, seed=None):
        """Hold RESET, settle, release, settle.  Returns the start state."""
        self.circuit.drive(self.reset_node, 1)
        self.settle(seed)

        still_set = [n for n in self.memory_relays() if self.result.states[n]]
        if still_set:
            raise AssertionError(f"RESET did not clear latches: {still_set}")

        self.circuit.drive(self.reset_node, 0)
        self.settle()

        state = self._state()
        if state != "LDI_A":
            raise AssertionError(f"ring restarted in {state}, want LDI_A")
        if self.read_register("A") != 0 or self.read_register("C") != 0:
            raise AssertionError(
                f"registers restarted at A={self.read_register('A')} "
                f"C={self.read_register('C')}, want 0/0"
            )
        return state

    def reset(self):
        """Boot from nothing: assert RESET with no seed, then release."""
        if self.result is not None:
            raise AssertionError("reset() must start from an unsolved circuit")
        return self.assert_reset()

    # -- reading -------------------------------------------------------------

    def _state(self):
        active = [
            name for name in STATES if self.result.states[f"SM.K.{name}.K"]
        ]
        if len(active) != 1:
            raise AssertionError(f"state ring is not one-hot: {active}")
        return active[0]

    def read_register(self, name):
        return _word(self.result, self.regs[name][2])

    def energized_relays(self):
        return sum(1 for value in self.result.states.values() if value)

    # -- datapath ------------------------------------------------------------

    def adder(self, a, b, cin):
        for node, bit in zip(self.a_nodes, _bits(a)):
            self.circuit.drive(node, bit)
        for node, bit in zip(self.b_nodes, _bits(b)):
            self.circuit.drive(node, bit)
        self.circuit.drive(self.cin, cin)
        self.settle()
        return _word(self.result, self.s_nodes), _bit(self.result, self.cout)

    def load(self, name, value):
        d_nodes, load, _ = self.regs[name]
        for node, bit in zip(d_nodes, _bits(value)):
            self.circuit.drive(node, bit)
        self.circuit.drive(load, 1)
        self.settle()
        self.circuit.drive(load, 0)
        self.settle()

    def _pulse(self):
        self.circuit.drive(self.step_node, 1)
        self.settle()
        self.circuit.drive(self.step_node, 0)
        self.settle()

    # -- running -------------------------------------------------------------

    def _execute(self, state):
        if state == "LDI_A":
            self.load("A", 0)
        elif state == "LDI_C":
            self.load("C", 1)
        elif state == "ADD":
            total, carry = self.adder(self.read_register("A"), self.read_register("C"), 0)
            self.load("A", total)
            if carry:
                raise AssertionError("unexpected carry out of the 4-bit adder")
        elif state == "INC":
            total, carry = self.adder(self.read_register("C"), 1, 0)
            self.load("C", total)
            if carry:
                raise AssertionError("unexpected carry out of the 4-bit adder")
        elif state == "JNZ6":
            pass  # the branch is decided by the ring (C6 contacts)
        elif state == "OUT":
            self.out = self.read_register("A")
        elif state == "HLT":
            pass

    def run(self, verbose=False):
        trace = []
        while True:
            state = self._state()
            self._execute(state)
            row = (state, self.read_register("A"), self.read_register("C"))
            trace.append(row)
            if verbose:
                print(f"{state:<6} A={row[1]:2d} C={row[2]:2d}")
            if state == "HLT":
                return trace
            self._pulse()


# ---------------------------------------------------------------------------
# Plain Python emulation of the same program (the reference trace)
# ---------------------------------------------------------------------------


def emulate():
    a = c = 0
    state = "LDI_A"
    out = None
    rows = []
    while True:
        if state == "LDI_A":
            a = 0
        elif state == "LDI_C":
            c = 1
        elif state == "ADD":
            a = (a + c) & 0xF
        elif state == "INC":
            c = (c + 1) & 0xF
        elif state == "OUT":
            out = a
        rows.append((state, a, c))
        if state == "HLT":
            return rows, out
        if state == "LDI_A":
            state = "LDI_C"
        elif state == "LDI_C":
            state = "ADD"
        elif state == "ADD":
            state = "INC"
        elif state == "INC":
            state = "JNZ6"
        elif state == "JNZ6":
            state = "ADD" if c != 6 else "OUT"
        elif state == "OUT":
            state = "HLT"


# ---------------------------------------------------------------------------
# Checks and demo
# ---------------------------------------------------------------------------


def _inject_seed(value):
    """A deterministic, arbitrary (not necessarily legal) latch state."""
    v = value

    def nxt():
        nonlocal v
        v = (v * 1103515245 + 12345) & 0x7FFFFFFF
        return v

    seed = {}
    for name in STATES:
        seed[f"SM.K.{name}.K"] = bool(nxt() & 1)
        seed[f"SM.M.{name}.K"] = bool(nxt() & 1)
    for reg in ("A", "C"):
        for i in range(4):
            seed[f"{reg}reg.bit{i}.latch.K"] = bool(nxt() & 1)
    return seed


def test_reset_from_arbitrary():
    machine = SumMachine()
    checked = 0
    for value in (3, 11, 77, 4242, 98765, 123456789, 314159265, 271828182):
        machine.assert_reset(_inject_seed(value))
        checked += 1
    print(f"RESET OK ({checked} arbitrary states)")


def test_program():
    machine = SumMachine()
    # Construction builds relays only: no driver, no solved state, no seed.
    if machine.circuit.drivers:
        raise AssertionError(
            f"construction already drives nodes: {sorted(machine.circuit.drivers)}"
        )
    if machine.result is not None:
        raise AssertionError("construction already solved/seeded the circuit")

    machine.reset()  # no seed is passed anywhere
    print("NO SEEDS")

    trace = machine.run(verbose=False)
    final_a = machine.read_register("A")
    final_c = machine.read_register("C")
    if not (final_a == 15 and final_c == 6 and machine.out == 15):
        raise AssertionError(
            f"program gave A={final_a} C={final_c} OUT={machine.out}, "
            f"want 15/6/15"
        )
    print(f"SUM MACHINE OK {final_a}")

    expected, expected_out = emulate()
    if trace != expected or expected_out != 15:
        raise AssertionError(
            f"trace differs:\n  relay:  {trace}\n  python: {expected}"
        )
    print("TRACE MATCH")

    # The only Python-driven node besides the adder inputs is the STEP clock.
    if machine.step_node not in machine.circuit.drivers:
        raise AssertionError("the STEP clock was never driven")
    print(f"TOTAL RELAYS {len(machine.circuit.relays)}")
    return machine


def run_tests():
    test_reset_from_arbitrary()
    test_program()
    return 0


def run_demo():
    machine = SumMachine()
    machine.reset()
    machine.run(verbose=True)
    print(f"1+2+3+4+5 = {machine.out}")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--test", action="store_true", help="run the checks")
    group.add_argument("--run", action="store_true", help="trace the 1..5 sum")
    args = parser.parse_args(argv)

    if args.test:
        return run_tests()
    return run_demo()


if __name__ == "__main__":
    raise SystemExit(main())
