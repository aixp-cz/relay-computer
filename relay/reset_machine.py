#!/usr/bin/env python3
"""Reset line for the sequencer state ring, and a count-up 3 * 5 program.

This module answers one question: can the whole machine be brought to a
known state *without seeding any latch*?  Two things are new compared with
``sequencer.py`` / ``full_machine.py``:

1. A single RESET relay sits in the coil supply of every state latch
   (K and M) and every A/C register latch, exactly the way
   ``clocked_counter.sr_latch_reset`` does it.  While RESET is asserted every
   memory relay loses its supply and drops to 0.  When RESET is released a
   start chain (RESET released AND the ring is empty) sets the LDI token, so
   the ring deterministically starts in the first state.
2. The C = 5 preload is gone.  The counter starts at 0 and counts *up*;
   a relay contact chain C0 . ~C1 . C2 . ~C3 detects C == 5 and the JNZ5
   state branches on it.  The program still computes 3 * 5 = 15.

Only the standard library is used.  Run from the repository root:

    python relay/reset_machine.py --test
    python relay/reset_machine.py --run

Clock
-----
The clock is a Python STEP pulse, as in ``full_machine.py``: ``_pulse()``
drives the ``RM.STEP`` node high and then low.  The state ring, the branch
and the reset/start logic are relay contacts.  The datapath values are
routed by Python (the same simplification ``sequencer.py`` uses); the adder
and the registers themselves are relay circuits.
"""

from __future__ import annotations

import argparse

from machine import _bit, _bits, _word, solve_from
from relay import GND, VCC, build_adder

STATES = ("LDI", "ADD", "INC", "JNZ5", "OUT", "HLT")


# ---------------------------------------------------------------------------
# Contact-level memory with a shared reset line
#
# These two helpers mirror clocked_counter.sr_latch_reset / d_latch_reset.
# They are copied locally so this module does not depend on clock.py.
# ---------------------------------------------------------------------------


def sr_latch_reset(circuit, s, r, q, prefix, rst):
    """Self-holding SR latch with a RESET contact in series with the coil.

        VCC - S.NO - P                VCC - K.NO - P        (set / hold)
        P - R.NC - X - RST.NC - XR - K.coil - GND
        K.NO : VCC - Q               K.NC : Q - GND          (read-out)

    With RST energised the memory relay loses its supply no matter what the
    set or hold path does, so the stored bit is forced to 0.  R is reset
    dominant over S while RST is released.
    """
    s_relay = circuit.add_relay(f"{prefix}.S", s, GND)
    r_relay = circuit.add_relay(f"{prefix}.R", r, GND)
    x = f"{prefix}.x"
    xr = f"{prefix}.xr"
    p = f"{prefix}.p"
    circuit.use(x, xr, p)
    k = circuit.add_relay(f"{prefix}.K", xr, GND)

    s_relay.contact("NO", VCC, p)
    k.contact("NO", VCC, p)
    r_relay.contact("NC", p, x)
    rst.contact("NC", x, xr)
    k.contact("NO", VCC, q)
    k.contact("NC", q, GND)
    circuit.use(s, r, q)


def d_latch_reset(circuit, d, en, q, prefix, rst):
    """Transparent D latch (machine.d_latch) on top of sr_latch_reset.

        VCC - D.NO - EN.NO - S          set when D and EN
        VCC - D.NC - EN.NO - R          reset when not D and EN

    EN=0 leaves S and R floating, so the latch holds.  RST forces Q to 0.
    """
    d_relay = circuit.add_relay(f"{prefix}.D", d, GND)
    en_relay = circuit.add_relay(f"{prefix}.EN", en, GND)
    s = f"{prefix}.s"
    r = f"{prefix}.r"
    s_mid = f"{prefix}.s_mid"
    r_mid = f"{prefix}.r_mid"
    circuit.use(s, r, s_mid, r_mid)

    d_relay.contact("NO", VCC, s_mid)
    en_relay.contact("NO", s_mid, s)
    d_relay.contact("NC", VCC, r_mid)
    en_relay.contact("NO", r_mid, r)

    sr_latch_reset(circuit, s, r, q, f"{prefix}.latch", rst)


# ---------------------------------------------------------------------------
# The reset machine
# ---------------------------------------------------------------------------


class ResetMachine:
    """One-hot K/M sequencer ring + A/C registers, all resettable.

    The ring is the master/slave ring from ``sequencer.py``: M latches load
    the next state while STEP is low, K latches copy M while STEP is high.
    Every K, M and register latch has the RST NC contact in its coil supply.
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
        self.rst_relay = self.circuit.add_relay("RST", self.reset_node, GND)

        # A and C registers, each bit a reset-capable D latch.
        self.regs = {}
        for name in ("A", "C"):
            self._add_register(name)

        # Python STEP pulse (the clock), as in full_machine.py.
        self.step_node = "RM.STEP"
        self.circuit.use(self.step_node)
        self.step_relay = self.circuit.add_relay("RM.CLK", self.step_node, GND)

        # K (visible state) latches.
        self.k_relays = {}
        self.k_sr = {}
        for name in STATES:
            relay, s, r = self._sr_cell(f"RM.K.{name}")
            self.k_relays[name] = relay
            self.k_sr[name] = (s, r)

        # Combinational next-state relays (LDI is only entered by start).
        self.n_relays = {}
        for name in STATES[1:]:
            node = f"RM.N.{name}.coil"
            self.circuit.use(node)
            self.n_relays[name] = self.circuit.add_relay(f"RM.N.{name}", node, GND)

        # M (next state) latches.
        self.m_relays = {}
        self.m_sr = {}
        for name in STATES:
            relay, s, r = self._sr_cell(f"RM.M.{name}")
            self.m_relays[name] = relay
            self.m_sr[name] = (s, r)

        self._build_compare5()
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

    def _build_compare5(self):
        """C5 is energised exactly when C == 5 (binary 0101).

            VCC - C0.NO - m0 - C1.NC - m1 - C2.NO - m2 - C3.NC - C5.coil - GND

        i.e. the relay expression C0 . ~C1 . C2 . ~C3.
        """
        q = self.regs["C"][2]
        self.c_bits = [
            self.circuit.add_relay(f"RM.C5.b{i}", node, GND)
            for i, node in enumerate(q)
        ]
        node = "RM.C5.coil"
        self.circuit.use(node)
        self.c5 = self.circuit.add_relay("RM.C5", node, GND)

        chain = (("NO", 0), ("NC", 1), ("NO", 2), ("NC", 3))
        previous = VCC
        for i, (kind, bit) in enumerate(chain):
            nxt = node if i == len(chain) - 1 else f"RM.C5.mid{i}"
            self.circuit.use(nxt)
            self.c_bits[bit].contact(kind, previous, nxt)
            previous = nxt

    def _wire_next(self):
        k, n = self.k_relays, self.n_relays

        # ADD = LDI or (JNZ5 and not C5)
        node = n["ADD"].coil_a
        k["LDI"].contact("NO", VCC, node)
        mid = self.circuit.new_node("RM.N.ADD.mid")
        k["JNZ5"].contact("NO", VCC, mid)
        self.c5.contact("NC", mid, node)

        k["ADD"].contact("NO", VCC, n["INC"].coil_a)
        k["INC"].contact("NO", VCC, n["JNZ5"].coil_a)

        # OUT = JNZ5 and C5
        mid = self.circuit.new_node("RM.N.OUT.mid")
        k["JNZ5"].contact("NO", VCC, mid)
        self.c5.contact("NO", mid, n["OUT"].coil_a)

        # HLT = OUT or HLT (self-holding)
        node = n["HLT"].coil_a
        k["OUT"].contact("NO", VCC, node)
        k["HLT"].contact("NO", VCC, node)

    def _wire_master(self):
        """M latches: load N while STEP is low, hold while STEP is high."""
        for name in STATES:
            s, r = self.m_sr[name]
            own = self.n_relays.get(name)
            if own is not None:
                mid = self.circuit.new_node(f"RM.M.{name}.set")
                own.contact("NO", VCC, mid)
                self.step_relay.contact("NC", mid, s)

            rmid = self.circuit.new_node(f"RM.M.{name}.reset")
            self.step_relay.contact("NC", VCC, rmid)
            for other, relay in self.n_relays.items():
                if other != name:
                    relay.contact("NO", rmid, r)

    def _wire_slave(self):
        """K latches: copy M while STEP is high, hold while STEP is low."""
        for name in STATES:
            s, r = self.k_sr[name]
            m = self.m_relays[name]

            mid = self.circuit.new_node(f"RM.K.{name}.set")
            m.contact("NO", VCC, mid)
            self.step_relay.contact("NO", mid, s)

            rmid = self.circuit.new_node(f"RM.K.{name}.reset")
            m.contact("NC", VCC, rmid)
            self.step_relay.contact("NO", rmid, r)

    def _build_start(self):
        """Start = RESET released AND the ring is empty -> set the LDI token.

            VCC - RST.NC - m - K.LDI.NC - ... - K.HLT.NC - K.LDI.s

        The last K.NC contact opens as soon as LDI is set, so the start
        pulse is self-clearing and the ring then runs from its own logic.
        """
        mid = "RM.START.mid"
        self.circuit.use(mid)
        self.rst_relay.contact("NC", VCC, mid)

        previous = mid
        for i, name in enumerate(STATES):
            if i == len(STATES) - 1:
                nxt = self.k_sr["LDI"][0]
            else:
                nxt = f"RM.START.mid{i}"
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
            raise AssertionError(f"reset machine {kind}")
        self.result = result
        return result

    def memory_relays(self):
        names = []
        for name in STATES:
            names.append(f"RM.K.{name}.K")
            names.append(f"RM.M.{name}.K")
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
        if state != "LDI":
            raise AssertionError(f"ring restarted in {state}, want LDI")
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
            name for name in STATES if self.result.states[f"RM.K.{name}.K"]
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
        if state == "LDI":
            self.load("A", 0)
            self.load("C", 0)
        elif state == "ADD":
            total, carry = self.adder(self.read_register("A"), 3, 0)
            self.load("A", total)
            if carry:
                raise AssertionError("unexpected carry out of the 4-bit adder")
        elif state == "INC":
            total, carry = self.adder(self.read_register("C"), 1, 0)
            self.load("C", total)
            if carry:
                raise AssertionError("unexpected carry out of the 4-bit adder")
        elif state == "JNZ5":
            pass  # the branch is decided by the ring (C5 contacts)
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
                print(f"{state:<4} A={row[1]:2d} C={row[2]:2d}")
            if state == "HLT":
                return trace
            self._pulse()


# ---------------------------------------------------------------------------
# Plain Python emulation of the same program (the reference trace)
# ---------------------------------------------------------------------------


def emulate():
    a = c = 0
    state = "LDI"
    out = None
    rows = []
    while True:
        if state == "LDI":
            a, c = 0, 0
        elif state == "ADD":
            a = (a + 3) & 0xF
        elif state == "INC":
            c = (c + 1) & 0xF
        elif state == "OUT":
            out = a
        rows.append((state, a, c))
        if state == "HLT":
            return rows, out
        if state == "LDI":
            state = "ADD"
        elif state == "ADD":
            state = "INC"
        elif state == "INC":
            state = "JNZ5"
        elif state == "JNZ5":
            state = "ADD" if c != 5 else "OUT"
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
        seed[f"RM.K.{name}.K"] = bool(nxt() & 1)
        seed[f"RM.M.{name}.K"] = bool(nxt() & 1)
    for reg in ("A", "C"):
        for i in range(4):
            seed[f"{reg}reg.bit{i}.latch.K"] = bool(nxt() & 1)
    return seed


def test_reset_from_arbitrary():
    machine = ResetMachine()
    checked = 0
    for value in (1, 7, 42, 1234, 99991, 305419896, 271828182, 161803398):
        seed = _inject_seed(value)
        machine.assert_reset(seed)
        checked += 1
    print(f"RESET OK ({checked} arbitrary states)")


def test_no_seeds_and_program():
    machine = ResetMachine()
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
    if machine.read_register("A") != 15 or machine.out != 15:
        raise AssertionError(
            f"program gave A={machine.read_register('A')} OUT={machine.out}, "
            f"want 15/15"
        )
    print("PROGRAM OK 15")

    expected, expected_out = emulate()
    if trace != expected or expected_out != 15:
        raise AssertionError(
            f"trace differs:\n  relay:  {trace}\n  python: {expected}"
        )
    print("TRACE MATCH")

    # The only Python-driven clock node is the STEP pulse (documented).
    clock_nodes = {machine.step_node}
    extra = set(machine.circuit.drivers) & {"FM.PHASE", "SEQ.STEP", "PULSE"}
    if extra - clock_nodes:
        raise AssertionError(f"unexpected clock drivers: {sorted(extra)}")

    print(f"TOTAL RELAYS {len(machine.circuit.relays)}")
    return machine


def run_tests():
    test_reset_from_arbitrary()
    test_no_seeds_and_program()
    return 0


def run_demo():
    machine = ResetMachine()
    machine.reset()
    machine.run(verbose=True)
    print(f"3 * 5 = {machine.out}")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--test", action="store_true", help="run the checks")
    group.add_argument("--run", action="store_true", help="trace 3 * 5")
    args = parser.parse_args(argv)

    if args.test:
        return run_tests()
    return run_demo()


if __name__ == "__main__":
    raise SystemExit(main())
