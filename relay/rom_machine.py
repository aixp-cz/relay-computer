#!/usr/bin/env python3
"""A relay machine whose control comes from a real relay instruction ROM.

The ring of ``unified_machine.py`` (``LDI_A -> LDI_C -> ALU -> INC ->
BRANCH -> (ALU | OUT) -> HLT``) is kept, but the two-way contact mux is gone.
The one-hot ring state *is* the ROM address, and every instruction-word bit
of every address is a relay:

    cell(addr, bank, bit):
        coil  = SEL(addr, bank) -> GND        (energised = address & bank)
        NO    = VCC -> CTRL.bit   if the stored bit is 1
        NO    = CTRL.bit -> GND   if the stored bit is 0

Exactly one address line and one program bank are active, so exactly one
cell per bit closes and every control line is a settled relay level.  There
is no ``if program == ...`` anywhere in the execution path: the words live
in the ROM cells and the program bank is chosen by two relays (P0, P1) with
contact combinations:

    program 1  P0.NO & P1.NC
    program 2  P0.NC & P1.NO
    program 3  P0.NO & P1.NO

Datapath: the verified relay adder from ``relay.py``, the A/C registers and
the RESET/start chain from ``machine.py`` / ``reset_machine.py``.  The clock
is the documented Python STEP pulse.  Python only routes settled levels
between the relay blocks (the same simplification the earlier machines use).

Only the standard library is used.  Run from the repository root:

    python relay/rom_machine.py --test
    python relay/rom_machine.py --run 1
    python relay/rom_machine.py --run 2
    python relay/rom_machine.py --run 3
"""

from __future__ import annotations

import argparse

from machine import _bit, _bits, _word, solve_from
from relay import GND, VCC, build_adder
from reset_machine import d_latch_reset, sr_latch_reset

STATES = ("LDI_A", "LDI_C", "ALU", "INC", "BRANCH", "OUT", "HLT")

# The instruction word.  Every field is one ROM bit per address per bank.
FIELDS = (
    "A_LOAD",
    "C_LOAD",
    "ALU_ADD",
    "BRANCH",
    "OUT",
    "HLT",
    "OP_SRC_C",
    "OP0",
    "OP1",
    "OP2",
    "OP3",
    "CMP0",
    "CMP1",
    "CMP2",
    "CMP3",
)
WORD_BITS = len(FIELDS)  # 15

# Three programs on the same ring shape.  ``init_c`` is loaded by LDI_C,
# ``alu_const`` is the ALU operand when ``use_c`` is false (otherwise the C
# register is the operand), ``compare`` ends the loop.
PROGRAMS = {
    1: {
        "name": "MULTIPLY",
        "init_c": 0,
        "alu_const": 3,
        "use_c": False,
        "compare": 5,
        "result": "3 * 5",
    },
    2: {
        "name": "SUM",
        "init_c": 1,
        "alu_const": 0,
        "use_c": True,
        "compare": 6,
        "result": "1+2+3+4+5",
    },
    3: {
        "name": "THIRD",
        "init_c": 0,
        "alu_const": 4,
        "use_c": False,
        "compare": 3,
        "result": "4 * 3",
    },
}

# Program select switch: (SEL0, SEL1).
SELECT = {1: (1, 0), 2: (0, 1), 3: (1, 1)}

# Contact kinds from P0, P1 that make each bank active.
BANK_CONTACTS = {1: ("NO", "NC"), 2: ("NC", "NO"), 3: ("NO", "NO")}


def _require(condition, message):
    if not condition:
        raise AssertionError(message)


def _bits4(value):
    return [(value >> i) & 1 for i in range(4)]


def program_words(spec):
    """The 15-bit instruction word of every ring state for one program."""
    words = {}
    cmp_bits = _bits4(spec["compare"])
    for state in STATES:
        word = {field: 0 for field in FIELDS}
        for i, bit in enumerate(cmp_bits):
            word[f"CMP{i}"] = bit

        if state == "LDI_A":
            word["A_LOAD"] = 1
        elif state == "LDI_C":
            word["C_LOAD"] = 1
            for i, bit in enumerate(_bits4(spec["init_c"])):
                word[f"OP{i}"] = bit
        elif state == "ALU":
            word["A_LOAD"] = 1
            word["ALU_ADD"] = 1
            if spec["use_c"]:
                word["OP_SRC_C"] = 1
            else:
                for i, bit in enumerate(_bits4(spec["alu_const"])):
                    word[f"OP{i}"] = bit
        elif state == "INC":
            word["C_LOAD"] = 1
            word["ALU_ADD"] = 1
            word["OP0"] = 1
        elif state == "BRANCH":
            word["BRANCH"] = 1
        elif state == "OUT":
            word["OUT"] = 1
        elif state == "HLT":
            word["HLT"] = 1
        words[state] = word
    return words


WORDS = {program: program_words(spec) for program, spec in PROGRAMS.items()}


class RomMachine:
    """Ring-addressed relay ROM + relay adder + resettable A/C registers.

    Memory (ring K/M latches, A/C register latches) is cleared by one RST
    relay whose NC contact is in every latch coil supply.  After RESET is
    released the start chain sets the LDI_A token, so no latch is seeded.
    """

    def __init__(self, program):
        _require(program in PROGRAMS, f"unknown program: {program!r}")
        self.program = program
        self.spec = PROGRAMS[program]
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

        # RESET line: one relay whose NC contact is in every latch coil.
        self.reset_node = "RESET"
        self.circuit.use(self.reset_node)
        self.rst_relay = self.circuit.add_relay("ROM.RST", self.reset_node, GND)

        # A and C registers, each bit a reset-capable D latch.
        self.regs = {}
        self.reg_latch = {}
        for name in ("A", "C"):
            self._add_register(name)

        # Python STEP pulse (the clock), as in reset_machine/unified_machine.
        self.step_node = "ROM.STEP"
        self.circuit.use(self.step_node)
        self.step_relay = self.circuit.add_relay("ROM.CLK", self.step_node, GND)

        # Program-select switch: two relays, three banks.
        self.sel_nodes = ("ROM.SEL0", "ROM.SEL1")
        self.circuit.use(*self.sel_nodes)
        self.p_relays = [
            self.circuit.add_relay("ROM.P0", self.sel_nodes[0], GND),
            self.circuit.add_relay("ROM.P1", self.sel_nodes[1], GND),
        ]

        # K (visible state) latches: the ROM address lines.
        self.k_relays = {}
        self.k_sr = {}
        for name in STATES:
            relay, s, r = self._sr_cell(f"ROM.K.{name}")
            self.k_relays[name] = relay
            self.k_sr[name] = (s, r)

        # Combinational next-state relays (LDI_A is only entered by start).
        self.n_relays = {}
        for name in STATES[1:]:
            node = f"ROM.N.{name}.coil"
            self.circuit.use(node)
            self.n_relays[name] = self.circuit.add_relay(f"ROM.N.{name}", node, GND)

        # M (next state) latches.
        self.m_relays = {}
        self.m_sr = {}
        for name in STATES:
            relay, s, r = self._sr_cell(f"ROM.M.{name}")
            self.m_relays[name] = relay
            self.m_sr[name] = (s, r)

        self._build_rom()
        self._build_compare()
        self._build_operand()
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
        self.reg_latch[name] = [
            next(
                rel
                for rel in self.circuit.relays
                if rel.name == f"{name}reg.bit{i}.latch.K"
            )
            for i in range(4)
        ]

    # -- the instruction ROM -------------------------------------------------

    def _build_rom(self):
        """One relay per (address, bank, instruction-word bit)."""
        self.control = {field: f"ROM.CTRL.{field}" for field in FIELDS}
        self.circuit.use(*self.control.values())
        p0, p1 = self.p_relays
        self.rom_cells = []

        for state in STATES:
            addr = f"ROM.ADDR.{state}"
            self.circuit.use(addr)
            self.k_relays[state].contact("NO", VCC, addr)

            for program in PROGRAMS:
                sel = f"ROM.ROWSEL.{state}.{program}"
                mid = f"{sel}.mid"
                self.circuit.use(sel, mid)
                kind0, kind1 = BANK_CONTACTS[program]
                p0.contact(kind0, addr, mid)
                p1.contact(kind1, mid, sel)

                word = WORDS[program][state]
                for field in FIELDS:
                    cell = self.circuit.add_relay(
                        f"ROM.C.{state}.{program}.{field}", sel, GND
                    )
                    line = self.control[field]
                    if word[field]:
                        cell.contact("NO", VCC, line)
                    else:
                        cell.contact("NO", line, GND)
                    self.rom_cells.append(cell)

        self.rom_addresses = len(STATES)
        self.rom_banks = len(PROGRAMS)

    # -- compare constant ----------------------------------------------------

    def _build_compare(self):
        """CMP energised exactly when C equals the ROM compare constant.

        For each bit the chain has two parallel contact paths:

            CC_i.NO & C_i.NO      (constant bit 1, register bit 1)
            CC_i.NC & C_i.NC      (constant bit 0, register bit 0)

        CC_i is a relay whose coil is the ROM CMPi line, C_i is the C
        register latch relay.  The four stages are in series into CMP.
        """
        c = self.reg_latch["C"]
        self.cc_relays = [
            self.circuit.add_relay(f"ROM.CC{i}", self.control[f"CMP{i}"], GND)
            for i in range(4)
        ]

        coil = "ROM.CMP.coil"
        self.circuit.use(coil)
        self.cmp = self.circuit.add_relay("ROM.CMP", coil, GND)

        previous = VCC
        for i in range(4):
            nxt = coil if i == 3 else self.circuit.new_node(f"ROM.CMP.n{i}")
            x = self.circuit.new_node(f"ROM.CMP.x{i}")
            y = self.circuit.new_node(f"ROM.CMP.y{i}")
            self.cc_relays[i].contact("NO", previous, x)
            c[i].contact("NO", x, nxt)
            self.cc_relays[i].contact("NC", previous, y)
            c[i].contact("NC", y, nxt)
            previous = nxt

    # -- ALU operand ---------------------------------------------------------

    def _build_operand(self):
        """Relay mux for the adder B input: OP_SRC_C ? C : ROM operand.

        For each bit:

            OPC.NO & C_i.NO   -> B_i        OPC.NO  B_i & C_i.NC -> GND
            OPC.NC & OC_i.NO  -> B_i        OPC.NC  B_i & OC_i.NC -> GND

        OPC's coil is the ROM OP_SRC_C line and OC_i's coil is the ROM OPi
        line, so the source is a settled relay level, not a Python branch.
        """
        self.opc_relay = self.circuit.add_relay(
            "ROM.OPC", self.control["OP_SRC_C"], GND
        )
        self.oc_relays = [
            self.circuit.add_relay(f"ROM.OC{i}", self.control[f"OP{i}"], GND)
            for i in range(4)
        ]

        c = self.reg_latch["C"]
        for i, target in enumerate(self.b_nodes):
            opc = self.opc_relay
            oc = self.oc_relays[i]
            m1 = self.circuit.new_node(f"ROM.OP.{i}.c.up")
            m2 = self.circuit.new_node(f"ROM.OP.{i}.c.dn")
            m3 = self.circuit.new_node(f"ROM.OP.{i}.k.up")
            m4 = self.circuit.new_node(f"ROM.OP.{i}.k.dn")

            opc.contact("NO", VCC, m1)
            c[i].contact("NO", m1, target)
            opc.contact("NO", target, m2)
            c[i].contact("NC", m2, GND)

            opc.contact("NC", VCC, m3)
            oc.contact("NO", m3, target)
            opc.contact("NC", target, m4)
            oc.contact("NC", m4, GND)

    # -- ring wiring ---------------------------------------------------------

    def _wire_next(self):
        k, n = self.k_relays, self.n_relays

        k["LDI_A"].contact("NO", VCC, n["LDI_C"].coil_a)
        k["LDI_C"].contact("NO", VCC, n["ALU"].coil_a)

        # BRANCH: back to ALU while C != const, on to OUT when C == const.
        mid = self.circuit.new_node("ROM.N.ALU.mid")
        k["BRANCH"].contact("NO", VCC, mid)
        self.cmp.contact("NC", mid, n["ALU"].coil_a)

        k["ALU"].contact("NO", VCC, n["INC"].coil_a)
        k["INC"].contact("NO", VCC, n["BRANCH"].coil_a)

        mid = self.circuit.new_node("ROM.N.OUT.mid")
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
                mid = self.circuit.new_node(f"ROM.M.{name}.set")
                own.contact("NO", VCC, mid)
                self.step_relay.contact("NC", mid, s)

            rmid = self.circuit.new_node(f"ROM.M.{name}.reset")
            self.step_relay.contact("NC", VCC, rmid)
            for other, relay in self.n_relays.items():
                if other != name:
                    relay.contact("NO", rmid, r)

    def _wire_slave(self):
        """K latches: copy M while STEP is high, hold while STEP is low."""
        for name in STATES:
            s, r = self.k_sr[name]
            m = self.m_relays[name]

            mid = self.circuit.new_node(f"ROM.K.{name}.set")
            m.contact("NO", VCC, mid)
            self.step_relay.contact("NO", mid, s)

            rmid = self.circuit.new_node(f"ROM.K.{name}.reset")
            m.contact("NC", VCC, rmid)
            self.step_relay.contact("NO", rmid, r)

    def _build_start(self):
        """RESET released AND ring empty -> set the LDI_A token (self-clearing)."""
        mid = "ROM.START.mid"
        self.circuit.use(mid)
        self.rst_relay.contact("NC", VCC, mid)

        previous = mid
        for i, name in enumerate(STATES):
            if i == len(STATES) - 1:
                nxt = self.k_sr["LDI_A"][0]
            else:
                nxt = f"ROM.START.mid{i}"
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
            raise AssertionError(f"ROM machine {kind}")
        self.result = result
        return result

    def memory_relays(self):
        names = []
        for name in STATES:
            names.append(f"ROM.K.{name}.K")
            names.append(f"ROM.M.{name}.K")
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
        """Boot from nothing: select the bank, assert RESET with no seed, release."""
        if self.result is not None:
            raise AssertionError("reset() must start from an unsolved circuit")
        sel0, sel1 = SELECT[self.program]
        self.circuit.drive(self.sel_nodes[0], sel0)
        self.circuit.drive(self.sel_nodes[1], sel1)
        return self.assert_reset()

    # -- reading -------------------------------------------------------------

    def _state(self):
        active = [name for name in STATES if self.result.states[f"ROM.K.{name}.K"]]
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
        return _word(self.result, self.b_nodes)

    def energized_relays(self):
        return sum(1 for value in self.result.states.values() if value)

    # -- datapath ------------------------------------------------------------

    def adder(self, a):
        """One trip through the relay adder; the B input comes from the mux."""
        for node, bit in zip(self.a_nodes, _bits(a)):
            self.circuit.drive(node, bit)
        self.circuit.drive(self.cin, 0)
        self.settle()
        return _word(self.result, self.s_nodes)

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

    def _execute(self):
        """Route the relay-settled control levels into the relay datapath."""
        a_load = self._level(self.control["A_LOAD"])
        c_load = self._level(self.control["C_LOAD"])
        alu_add = self._level(self.control["ALU_ADD"])
        out_en = self._level(self.control["OUT"])

        if a_load and c_load:
            raise AssertionError("A_LOAD and C_LOAD asserted together")
        if a_load:
            if alu_add:
                self.load("A", self.adder(self.read_register("A")))
            else:
                self.load("A", self.read_operand())
        elif c_load:
            if alu_add:
                self.load("C", self.adder(self.read_register("C")))
            else:
                self.load("C", self.read_operand())
        elif out_en:
            self.out = self.read_register("A")
        else:
            branch = self._level(self.control["BRANCH"])
            hlt = self._level(self.control["HLT"])
            if not (branch or hlt):
                raise AssertionError("no control line active")

    def run(self, verbose=False):
        trace = []
        while True:
            state = self._state()
            self._execute()
            row = (state, self.read_register("A"), self.read_register("C"))
            trace.append(row)
            if verbose:
                print(f"{state:<6} A={row[1]:2d} C={row[2]:2d}")
            if state == "HLT":
                return trace
            self._pulse()


# ---------------------------------------------------------------------------
# Plain Python emulation (the reference trace)
# ---------------------------------------------------------------------------


def emulate(program):
    spec = PROGRAMS[program]
    a = c = 0
    state = "LDI_A"
    out = None
    rows = []
    while True:
        if state == "LDI_A":
            a = 0
        elif state == "LDI_C":
            c = spec["init_c"]
        elif state == "ALU":
            operand = c if spec["use_c"] else spec["alu_const"]
            a = (a + operand) & 0xF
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
            state = "ALU" if c != spec["compare"] else "OUT"
        elif state == "OUT":
            state = "HLT"


# ---------------------------------------------------------------------------
# Checks and demo
# ---------------------------------------------------------------------------


def check_program(program, verbose=False):
    machine = RomMachine(program)
    # Construction builds relays only: no driver, no solved state, no seed.
    if machine.circuit.drivers:
        raise AssertionError(
            f"construction already drives nodes: {sorted(machine.circuit.drivers)}"
        )
    if machine.result is not None:
        raise AssertionError("construction already solved/seeded the circuit")

    machine.reset()  # no latch seed is passed anywhere
    trace = machine.run(verbose=verbose)

    expected, expected_out = emulate(program)
    if trace != expected:
        raise AssertionError(
            f"program {program} trace differs:\n"
            f"  relay:  {trace}\n  python: {expected}"
        )
    final_a = machine.read_register("A")
    if machine.out != expected_out or final_a != expected_out:
        raise AssertionError(
            f"program {program}: final A={final_a} OUT={machine.out}, "
            f"want {expected_out}"
        )
    return machine, trace


def run_tests():
    machines = []
    for program in PROGRAMS:
        machine, _ = check_program(program)
        machines.append(machine)

    relays = len(machines[0].circuit.relays)
    for machine in machines[1:]:
        _require(
            len(machine.circuit.relays) == relays,
            "the programs built different circuits",
        )

    print("ROM OK")
    for program in PROGRAMS:
        print(f"PROGRAM {program} MATCH")
    print("NO SEEDS")
    print(f"ROM SIZE {machines[0].rom_addresses}x{WORD_BITS}")
    print(
        f"ROM CELLS {len(machines[0].rom_cells)}"
        f" ({machines[0].rom_addresses} addresses x {WORD_BITS} bits"
        f" x {machines[0].rom_banks} banks)"
    )
    print(f"TOTAL RELAYS {relays}")
    return 0


def run_demo(program):
    machine = RomMachine(program)
    machine.reset()
    machine.run(verbose=True)
    spec = PROGRAMS[program]
    print(f"{spec['name']} {spec['result']} = {machine.out}")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--test", action="store_true", help="run all three programs")
    group.add_argument("--run", type=int, choices=tuple(PROGRAMS), help="trace one program")
    args = parser.parse_args(argv)

    if args.test:
        return run_tests()
    return run_demo(args.run)


if __name__ == "__main__":
    raise SystemExit(main())
