#!/usr/bin/env python3
"""One relay machine, two programs chosen by a program-select relay.

The multiply machine (``reset_machine.py``) and the sum machine
(``sum_machine.py``) each hardwire their own control ring.  Here both
programs run on the *same* ring:

    LDI_A -> LDI_C -> ALU -> INC -> BRANCH -> (ALU | OUT) -> HLT

Both programs have exactly that shape when written count-up:

    MULTIPLY            SUM
    A = 0               A = 0
    C = 0               C = 1
    A = A + 3           A = A + C
    C = C + 1           C = C + 1
    if C != 5: repeat   if C != 6: repeat
    OUT                 OUT
    HLT                 HLT

so the only things that differ are three constants (C preload, ALU
operand, compare constant).  A single P relay selects the program:

    P energised (P_SEL = 1)  ->  MULTIPLY
    P released  (P_SEL = 0)  ->  SUM

Every program-dependent value is a contact mux ``(P.NO and A) or
(P.NC and B)``.  The ALU operand is a 4-bit relay mux: for each bit the
MULTIPLY source is a constant and the SUM source is either a constant or
the matching C register bit.  The compare constant is picked the same way
(the one bit that differs between 5 = 0101 and 6 = 0110 is driven by P).

The datapath is the verified relay adder plus the reset-capable A/C
registers (``machine.py`` / ``reset_machine.py``).  The clock is a Python
STEP pulse (documented), and RESET + the start chain come from
``reset_machine.py`` so the ring boots with no latch seed.

Only the standard library is used.  Run from the repository root:

    python relay/unified_machine.py --test
    python relay/unified_machine.py --run multiply
    python relay/unified_machine.py --run sum
"""

from __future__ import annotations

import argparse

from machine import _bit, _bits, _word, solve_from
from relay import GND, VCC, build_adder
from reset_machine import d_latch_reset, sr_latch_reset

STATES = ("LDI_A", "LDI_C", "ALU", "INC", "BRANCH", "OUT", "HLT")
PROGRAMS = ("multiply", "sum")

# Program-dependent 4-bit ALU operand, per state.
# MULTIPLY is fully constant; SUM uses the C register in the ALU state.
MUL_OPERAND = {"LDI_A": 0, "LDI_C": 0, "ALU": 3, "INC": 1, "BRANCH": 0, "OUT": 0, "HLT": 0}
SUM_OPERAND = {"LDI_A": 0, "LDI_C": 1, "INC": 1, "BRANCH": 0, "OUT": 0, "HLT": 0}
# (SUM's ALU operand is C itself and is wired as a contact branch.)

# Compare constant per program: C == 5 for MULTIPLY, C == 6 for SUM.
COMPARE = {"multiply": 5, "sum": 6}


def _require(condition, message):
    if not condition:
        raise AssertionError(message)


class UnifiedMachine:
    """The shared ring, the program-select ROM and the relay datapath.

    Memory (ring latches, A/C register latches) is reset by a single RST
    relay whose NC contact sits in every latch coil supply.  After RESET is
    released, a start chain (RESET released AND the ring is empty) sets the
    LDI_A token, so nothing is seeded.
    """

    def __init__(self, program):
        _require(program in PROGRAMS, f"unknown program: {program!r}")
        self.program = program
        self.result = None
        self.out = None

        (
            self.circuit,
            self.a_nodes,
            self.b_nodes,
            self.s_nodes,
            self.cin,
            self.cout,
        ) = build_adder()
        self.adder_relays = len(self.circuit.relays)

        # Program select.  P energised = MULTIPLY (program A).
        self.p_sel = "UNI.P_SEL"
        self.circuit.use(self.p_sel)
        self.p_relay = self.circuit.add_relay("UNI.P", self.p_sel, GND)

        # RESET line: one relay whose NC contact is in every latch coil.
        self.reset_node = "RESET"
        self.circuit.use(self.reset_node)
        self.rst_relay = self.circuit.add_relay("UNI.RST", self.reset_node, GND)

        # A and C registers, each bit a reset-capable D latch.
        self.regs = {}
        self.reg_latch = {}
        for name in ("A", "C"):
            self._add_register(name)

        # Python STEP pulse (the clock), as in full_machine / reset_machine.
        self.step_node = "UNI.STEP"
        self.circuit.use(self.step_node)
        self.step_relay = self.circuit.add_relay("UNI.CLK", self.step_node, GND)

        # K (visible state) latches.
        self.k_relays = {}
        self.k_sr = {}
        for name in STATES:
            relay, s, r = self._sr_cell(f"UNI.K.{name}")
            self.k_relays[name] = relay
            self.k_sr[name] = (s, r)

        # Combinational next-state relays (LDI_A is only entered by start).
        self.n_relays = {}
        for name in STATES[1:]:
            node = f"UNI.N.{name}.coil"
            self.circuit.use(node)
            self.n_relays[name] = self.circuit.add_relay(f"UNI.N.{name}", node, GND)

        # M (next state) latches.
        self.m_relays = {}
        self.m_sr = {}
        for name in STATES:
            relay, s, r = self._sr_cell(f"UNI.M.{name}")
            self.m_relays[name] = relay
            self.m_sr[name] = (s, r)

        self._build_compare()
        self._build_rom()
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
            d_latch_reset(self.circuit, d, load, q, f"{name}reg.bit{i}", self.rst_relay)
        self.regs[name] = (d_nodes, load, q_nodes)
        # The latch memory relay doubles as the sense relay for compare
        # contacts (it already drives the q read-out contacts).
        self.reg_latch[name] = [
            next(rel for rel in self.circuit.relays if rel.name == f"{name}reg.bit{i}.latch.K")
            for i in range(4)
        ]

    # -- compare constant ----------------------------------------------------

    def _build_compare(self):
        """CMP energised exactly when C equals the selected constant.

        5 = 0101 and 6 = 0110 share bit 2 = 1 and bit 3 = 0, and differ in
        bits 0 and 1:

                    bit0  bit1
            MULTIPLY  1     0
            SUM       0     1

        so the equality chain is

            VCC - C2.NO - C3.NC - [ bit0 == const0 ] - [ bit1 == const1 ]
                                                        - CMP.coil - GND

        Each differing bit is two parallel contact paths selected by P:

            bit0:  (P.NO & C0.NO) | (P.NC & C0.NC)
            bit1:  (P.NO & C1.NC) | (P.NC & C1.NO)

        The constant bits are therefore chosen by P contacts, not by Python.
        """
        c = self.reg_latch["C"]
        cmp_coil = "UNI.CMP.coil"
        self.circuit.use(cmp_coil)
        self.cmp = self.circuit.add_relay("UNI.CMP", cmp_coil, GND)

        # The two program-dependent constant bits, exposed for the report.
        self.cc0 = "UNI.CC0"
        self.cc1 = "UNI.CC1"
        self.circuit.use(self.cc0, self.cc1)
        self.p_relay.contact("NO", VCC, self.cc0)
        self.p_relay.contact("NC", self.cc0, GND)
        self.p_relay.contact("NC", VCC, self.cc1)
        self.p_relay.contact("NO", self.cc1, GND)

        m0 = self.circuit.new_node("UNI.CMP.m0")
        m1 = self.circuit.new_node("UNI.CMP.m1")
        m2 = self.circuit.new_node("UNI.CMP.m2")
        x0 = self.circuit.new_node("UNI.CMP.x0")
        y0 = self.circuit.new_node("UNI.CMP.y0")
        x1 = self.circuit.new_node("UNI.CMP.x1")
        y1 = self.circuit.new_node("UNI.CMP.y1")

        # Bits 2 and 3 are the same for both programs.
        c[2].contact("NO", VCC, m0)
        c[3].contact("NC", m0, m1)

        # Bit 0: MULTIPLY needs C0 = 1, SUM needs C0 = 0.
        self.p_relay.contact("NO", m1, x0)
        c[0].contact("NO", x0, m2)
        self.p_relay.contact("NC", m1, y0)
        c[0].contact("NC", y0, m2)

        # Bit 1: MULTIPLY needs C1 = 0, SUM needs C1 = 1.
        self.p_relay.contact("NO", m2, x1)
        c[1].contact("NC", x1, cmp_coil)
        self.p_relay.contact("NC", m2, y1)
        c[1].contact("NO", y1, cmp_coil)

    # -- relay ROM -----------------------------------------------------------

    def _state_bus(self, node, ones):
        """Drive ``node`` from the one-hot ring: VCC in ``ones`` states, else GND."""
        self.circuit.use(node)
        for name in STATES:
            if name in ones:
                self.k_relays[name].contact("NO", VCC, node)
            else:
                self.k_relays[name].contact("NO", node, GND)

    def _operand_bit(self, i):
        """One bit of the program-selected ALU operand.

        AOP (MULTIPLY source) is a constant per state.
        BOP (SUM source) is a constant per state, except in ALU where it
        follows C_i (a series K_ALU.NO - C_i contact).
        OP = P.NO ? AOP : BOP  -- the contact mux.
        """
        aop = f"UNI.AOP{i}"
        bop = f"UNI.BOP{i}"
        op = f"UNI.OP{i}"
        self.circuit.use(aop, bop, op)

        for name in STATES:
            if (MUL_OPERAND[name] >> i) & 1:
                self.k_relays[name].contact("NO", VCC, aop)
            else:
                self.k_relays[name].contact("NO", aop, GND)

        for name in STATES:
            if name == "ALU":
                # SUM ALU operand is the C register bit (driven node).
                self.k_relays[name].contact("NO", self.regs["C"][2][i], bop)
            elif (SUM_OPERAND[name] >> i) & 1:
                self.k_relays[name].contact("NO", VCC, bop)
            else:
                self.k_relays[name].contact("NO", bop, GND)

        self.p_relay.contact("NO", aop, op)
        self.p_relay.contact("NC", bop, op)

    def _build_rom(self):
        # Control fields that are the same for both programs are decoded
        # straight from the ring (the P mux is only needed where they differ,
        # i.e. the ALU operand and the compare constant).
        self.a_load = "UNI.A_LOAD"
        self.c_load = "UNI.C_LOAD"
        self.alu_op = "UNI.ALU_OP"
        self.out_en = "UNI.OUT"
        self.hlt = "UNI.HLT"
        self.branch = "UNI.BRANCH"

        self._state_bus(self.a_load, {"LDI_A", "ALU"})
        self._state_bus(self.c_load, {"LDI_C", "INC"})
        self._state_bus(self.alu_op, {"ALU", "INC"})
        self._state_bus(self.out_en, {"OUT"})
        self._state_bus(self.hlt, {"HLT"})
        self._state_bus(self.branch, {"BRANCH"})

        self.op_nodes = [f"UNI.OP{i}" for i in range(4)]
        for i in range(4):
            self._operand_bit(i)

    # -- ring wiring ---------------------------------------------------------

    def _wire_next(self):
        k, n = self.k_relays, self.n_relays

        k["LDI_A"].contact("NO", VCC, n["LDI_C"].coil_a)
        k["LDI_C"].contact("NO", VCC, n["ALU"].coil_a)

        # BRANCH: back to ALU while C != const, on to OUT when C == const.
        mid = self.circuit.new_node("UNI.N.ALU.mid")
        k["BRANCH"].contact("NO", VCC, mid)
        self.cmp.contact("NC", mid, n["ALU"].coil_a)

        k["ALU"].contact("NO", VCC, n["INC"].coil_a)
        k["INC"].contact("NO", VCC, n["BRANCH"].coil_a)

        mid = self.circuit.new_node("UNI.N.OUT.mid")
        k["BRANCH"].contact("NO", VCC, mid)
        self.cmp.contact("NO", mid, n["OUT"].coil_a)

        # HLT = OUT or HLT (self-holding).
        node = n["HLT"].coil_a
        k["OUT"].contact("NO", VCC, node)
        k["HLT"].contact("NO", VCC, node)

    def _wire_master(self):
        """M latches: load N while STEP is low, hold while STEP is high."""
        for name in STATES:
            s, r = self.m_sr[name]
            own = self.n_relays.get(name)
            if own is not None:
                mid = self.circuit.new_node(f"UNI.M.{name}.set")
                own.contact("NO", VCC, mid)
                self.step_relay.contact("NC", mid, s)

            rmid = self.circuit.new_node(f"UNI.M.{name}.reset")
            self.step_relay.contact("NC", VCC, rmid)
            for other, relay in self.n_relays.items():
                if other != name:
                    relay.contact("NO", rmid, r)

    def _wire_slave(self):
        """K latches: copy M while STEP is high, hold while STEP is low."""
        for name in STATES:
            s, r = self.k_sr[name]
            m = self.m_relays[name]

            mid = self.circuit.new_node(f"UNI.K.{name}.set")
            m.contact("NO", VCC, mid)
            self.step_relay.contact("NO", mid, s)

            rmid = self.circuit.new_node(f"UNI.K.{name}.reset")
            m.contact("NC", VCC, rmid)
            self.step_relay.contact("NO", rmid, r)

    def _build_start(self):
        """RESET released AND ring empty -> set the LDI_A token (self-clearing)."""
        mid = "UNI.START.mid"
        self.circuit.use(mid)
        self.rst_relay.contact("NC", VCC, mid)

        previous = mid
        for i, name in enumerate(STATES):
            if i == len(STATES) - 1:
                nxt = self.k_sr["LDI_A"][0]
            else:
                nxt = f"UNI.START.mid{i}"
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
            raise AssertionError(f"unified machine {kind}")
        self.result = result
        return result

    def memory_relays(self):
        names = []
        for name in STATES:
            names.append(f"UNI.K.{name}.K")
            names.append(f"UNI.M.{name}.K")
        for reg in ("A", "C"):
            for i in range(4):
                names.append(f"{reg}reg.bit{i}.latch.K")
        return names

    def assert_reset(self, seed=None):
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
        """Boot from nothing: select the program, assert RESET with no seed, release."""
        if self.result is not None:
            raise AssertionError("reset() must start from an unsolved circuit")
        self.circuit.drive(self.p_sel, 1 if self.program == "multiply" else 0)
        return self.assert_reset()

    # -- reading -------------------------------------------------------------

    def _state(self):
        active = [name for name in STATES if self.result.states[f"UNI.K.{name}.K"]]
        if len(active) != 1:
            raise AssertionError(f"state ring is not one-hot: {active}")
        return active[0]

    def _level(self, node):
        value = self.result.level(node)
        if value not in (0, 1):
            raise AssertionError(f"node {node} has no logic level: {value!r}")
        return value

    def read_register(self, name):
        return _word(self.result, self.regs[name][2])

    def read_operand(self):
        return _word(self.result, self.op_nodes)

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
        """Route the relay-decoded control lines into the relay datapath.

        The operand value and the compare constant were already selected by
        P contacts; Python only transports the settled levels.
        """
        a_load = self._level(self.a_load)
        c_load = self._level(self.c_load)
        alu_op = self._level(self.alu_op)
        out_en = self._level(self.out_en)
        operand = self.read_operand()

        if a_load:
            if alu_op:
                total, carry = self.adder(self.read_register("A"), operand, 0)
                self.load("A", total)
            else:
                self.load("A", operand)
            if a_load and alu_op and carry:
                raise AssertionError("unexpected carry out of the 4-bit adder")
        elif c_load:
            if alu_op:
                total, carry = self.adder(self.read_register("C"), operand, 0)
                self.load("C", total)
            else:
                self.load("C", operand)
            if c_load and alu_op and carry:
                raise AssertionError("unexpected carry out of the 4-bit adder")
        elif out_en:
            self.out = self.read_register("A")
        else:
            if state not in ("BRANCH", "HLT"):
                raise AssertionError(f"no control line active in state {state}")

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
# Plain Python emulation of the selected program (the reference trace)
# ---------------------------------------------------------------------------


def emulate(program):
    a = c = 0
    state = "LDI_A"
    out = None
    rows = []
    while True:
        if state == "LDI_A":
            a = 0
        elif state == "LDI_C":
            c = 0 if program == "multiply" else 1
        elif state == "ALU":
            a = (a + (3 if program == "multiply" else c)) & 0xF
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
            state = "ALU"
        elif state == "ALU":
            state = "INC"
        elif state == "INC":
            state = "BRANCH"
        elif state == "BRANCH":
            state = "ALU" if c != COMPARE[program] else "OUT"
        elif state == "OUT":
            state = "HLT"


# ---------------------------------------------------------------------------
# Checks and demo
# ---------------------------------------------------------------------------


def check_program(program, verbose=False):
    machine = UnifiedMachine(program)
    # Construction builds relays only: no driver, no solved state, no seed.
    if machine.circuit.drivers:
        raise AssertionError(f"construction already drives nodes: {sorted(machine.circuit.drivers)}")
    if machine.result is not None:
        raise AssertionError("construction already solved/seeded the circuit")

    machine.reset()  # no seed is passed anywhere
    trace = machine.run(verbose=verbose)

    final_a = machine.read_register("A")
    if not (final_a == 15 and machine.out == 15):
        raise AssertionError(
            f"{program}: final A={final_a} OUT={machine.out}, want 15/15"
        )

    expected, expected_out = emulate(program)
    if trace != expected or expected_out != 15:
        raise AssertionError(
            f"{program} trace differs:\n  relay:  {trace}\n  python: {expected}"
        )
    return machine, trace


def run_tests():
    multiply, _ = check_program("multiply")
    print("MULTIPLY MATCH")
    total, _ = check_program("sum")
    print("SUM MATCH")

    print("UNIFIED OK")
    print("NO SEEDS")

    relays = len(multiply.circuit.relays)
    _require(relays == len(total.circuit.relays), "the two runs built different circuits")
    print(f"TOTAL RELAYS {relays}")
    return 0


def run_demo(program):
    machine = UnifiedMachine(program)
    machine.reset()
    machine.run(verbose=True)
    if program == "multiply":
        print(f"3 * 5 = {machine.out}")
    else:
        print(f"1+2+3+4+5 = {machine.out}")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--test", action="store_true", help="run both programs")
    group.add_argument("--run", choices=PROGRAMS, help="trace one program")
    args = parser.parse_args(argv)

    if args.test:
        return run_tests()
    return run_demo(args.run)


if __name__ == "__main__":
    raise SystemExit(main())
