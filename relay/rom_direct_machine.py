#!/usr/bin/env python3
"""ROM machine with a fully relay-wired two-phase datapath.

``rom_machine.py`` keeps the datapath routing in Python: ``_execute`` reads the
settled ROM control levels and then calls ``load()`` / ``adder()``, which drive
the register D inputs and LOAD lines from Python.  This module removes that
routing.  Every register D input and every register LOAD line is a relay
contact; Python only freezes the analog clock and drives the boot lines.

Two-phase clock
---------------
The analog buzzer clock of ``rom_analog_machine.py`` (NC-opening event =
phase E, rest of the period = phase W) still sets STEP.  STEP now also gates
the datapath, exactly like the shadow/result interlock of ``full_machine.py``.
One period is processed as **W then E**:

    phase W (STEP = 0)
        SHADOW_LOAD = 0, the shadow holds the sum captured for the current
        state.  A/C LOAD = control AND NOT STEP, so A or C commits the held
        shadow and the carry latch commits the held shadow carry.  The ring's
        master (M) bank loads the next state from the current K state in the
        same phase, while K holds.

    phase E (STEP = 1)
        The NC opening.  The slave (K) bank copies M, so the token advances
        exactly one state, and the shadow (SHADOW_LOAD = STEP) captures the
        adder sum for that new state.  A/C LOAD = 0, so no register changes.

Root cause of the old "LDI_A is skipped" behaviour
--------------------------------------------------
With the opposite order (E then W) the slave K copied M during E, *before*
the instruction was committed in W.  After RESET the ring is K = LDI_A but
the master bank already holds M = LDI_C (loaded while STEP was low during the
reset settle), so the first E moved K to LDI_C and the first W executed
LDI_C.  LDI_A was only ever a printed trace row, never clocked.  Processing W
first commits LDI_A while K still holds LDI_A; only the following E advances
to LDI_C.  One period is now exactly one state, and LDI_A is the first
executed state after reset release.

Because the adder's A input is taken from the register Q nodes through
contacts (never from the shadow or from a D input), no ``A := A + n``
combinational loop can form: the adder feeds only the shadow, the shadow
feeds only the register D inputs.

Relay-wired datapath
--------------------
* adder A input:  INC ? C.q : (ALU_ADD ? A.q : GND)   (relay mux)
* adder B input:  the ROM operand mux of ``rom_machine.py``
                  (OP_SRC_C / OP0..3 drive it)
* adder carry in: the carry latch Q, gated by CIN_EN = A_LOAD AND ALU_ADD
                  (GND for the counter increment and for the loads)
* carry latch:    a D latch holding the adder carry-out.  A shadow carry
                  (EN = STEP) captures the adder carry-out in phase E; the
                  carry latch loads it in phase W, gated by STEP.NC AND
                  CIN_EN -- the same two-phase interlock as the register
                  write, so no combinational loop forms.
* A/C D inputs:   the shadow Q nodes (the shadow latch output is the D level)
* A/C LOAD:       A_LOAD / C_LOAD relay contacts in series with STEP.NC
* INC:            the relay level C_LOAD AND ALU_ADD
* branch:         BRANCH_ON_CARRY ? carry-latch Q : CMP, a relay mux feeding
                  the BRANCH next-state contacts (RD.BCOND)
* compare:        the CMP0..3 contact chain of ``rom_machine.py``
* ring / ROM:     ``rom_machine.py``, reset / start chain unchanged
* clock:          the analog buzzer / edge contacts of
                  ``rom_analog_machine.py``; the clock node is never driven

Relay-held program bank
-----------------------
The program-bank switch is no longer a Python driver.  A 3-bit relay register
(three ``machine.d_latch`` cells) holds the bank number, and the ROM bank
select contacts read its Q nodes (``ROM.PRG.Q0`` / ``Q1`` / ``Q2``), so during
a run ``ROM.SEL0`` / ``ROM.SEL1`` are relay levels, not drivers.  The harness
only loads the register, which is configuration, not datapath:

    RESET         the reset line (asserted, then released)
    ROM.PRG.D0    bank bit 0 (desired program number, configuration data)
    ROM.PRG.D1    bank bit 1 (desired program number, configuration data)
    ROM.PRG.D2    bank bit 2 (desired program number, configuration data)
    ROM.PRG.LOAD  load pulse for the bank register

Five program banks share the ROM: MULTIPLY (3 * 5), SUM (1+2+3+4+5), THIRD
(4 * 3), EIGHT (2+2+2+2 = 8) and OVERFLOW (a carry-based loop that overflows
4 bits).

The analog clock relays (RC.buzz.K, RC.edge.E) are *frozen* by the solver,
not driven through ``Circuit.drivers``.  ``run_tests`` asserts that no other
node -- in particular no ``A.d*`` / ``C.d*`` / ``A.load`` / ``C.load`` -- is
ever a driver, and that ``ROM.SEL0`` / ``ROM.SEL1`` never are.

Only the standard library is used.  Run from the repository root:

    python relay/rom_direct_machine.py --test
    python relay/rom_direct_machine.py --run 1
    python relay/rom_direct_machine.py --run 2
    python relay/rom_direct_machine.py --run 3
    python relay/rom_direct_machine.py --run 4
    python relay/rom_direct_machine.py --run 5
"""

from __future__ import annotations

import argparse

from analog_clock import Params, analyze
from analog_computer import measured_periods
from machine import _bit, d_latch
from relay import GND, VCC
from reset_machine import d_latch_reset
from rom_analog_machine import RomAnalogMachine
import rom_machine as _rom_machine
from rom_machine import FIELDS as _BASE_FIELDS, STATES

# ``rom_machine`` is only read for its ring shape (STATES) and its base field
# list.  Everything this module executes lives in the local tables below; the
# shared ``rom_machine.PROGRAMS`` / ``rom_machine.WORDS`` are never written.
#
# Snapshot of those shared tables at import time.  run_tests() asserts it is
# still the original three-bank table after this module is imported,
# instantiated and re-imported.
_ROM_PROGRAMS_AT_IMPORT = tuple(_rom_machine.PROGRAMS)
_ROM_WORDS_AT_IMPORT = tuple(_rom_machine.WORDS)

# The carry-based branch condition is one more instruction-word bit.  It is
# part of this module's own 16-bit word; ``rom_machine`` keeps its 15-bit view.
FIELDS = _BASE_FIELDS + ("BRANCH_ON_CARRY",)
WORD_BITS = len(FIELDS)  # 16

# Five program banks owned by this module: the three shared programs copied
# here (so the shared table is never extended) plus EIGHT (2+2+2+2 = 8) and
# OVERFLOW (a carry-based loop that overflows 4 bits).  ``init_c`` is loaded by
# LDI_C, ``alu_const`` is the ALU operand when ``use_c`` is false (otherwise C
# is the operand) and ``compare`` ends the loop.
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
    4: {
        "name": "EIGHT",
        "init_c": 0,
        "alu_const": 2,
        "use_c": False,
        "compare": 4,
        "result": "2+2+2+2",
    },
    5: {
        "name": "OVERFLOW",
        "init_c": 0,
        "alu_const": 10,
        "use_c": False,
        "branch_on_carry": True,
        "result": "10+10 overflow",
    },
}


def _bits4(value):
    return [(value >> i) & 1 for i in range(4)]


def _program_words(spec):
    """The instruction word of every ring state for one program.

    This is ``rom_machine.program_words`` against this module's FIELDS; the
    extra BRANCH_ON_CARRY bit is 0 unless the bank sets it explicitly.
    """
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
            if spec.get("branch_on_carry"):
                word["BRANCH_ON_CARRY"] = 1
        elif state == "OUT":
            word["OUT"] = 1
        elif state == "HLT":
            word["HLT"] = 1
        words[state] = word
    return words


WORDS = {
    program: _program_words(spec)
    for program, spec in PROGRAMS.items()
    if "compare" in spec
}


def _overflow_words():
    """The instruction word of the fifth bank, one dict per ring state.

    The ring shape is shared, so the words are: LDI_A loads A=0 (its operand),
    LDI_C loads C=0, ALU adds 10 to A with the latched carry as carry-in, INC
    bumps C (carry-in gated off for the counter), BRANCH tests the carry latch,
    OUT/HLT finish.  LDI_A is clocked like every other state (see
    ``emulate_overflow``).
    """
    words = {}
    for state in STATES:
        word = {field: 0 for field in FIELDS}
        if state == "LDI_A":
            word["A_LOAD"] = 1
        elif state == "LDI_C":
            word["C_LOAD"] = 1
        elif state == "ALU":
            word["A_LOAD"] = 1
            word["ALU_ADD"] = 1
            word["OP1"] = 1
            word["OP3"] = 1  # operand 10
        elif state == "INC":
            word["C_LOAD"] = 1
            word["ALU_ADD"] = 1
            word["OP0"] = 1  # operand 1
        elif state == "BRANCH":
            word["BRANCH"] = 1
            word["BRANCH_ON_CARRY"] = 1
        elif state == "OUT":
            word["OUT"] = 1
        elif state == "HLT":
            word["HLT"] = 1
        words[state] = word
    return words


WORDS[5] = _overflow_words()

# Bank number held by the relay program register, as (Q0, Q1, Q2).
SELECT = {
    1: (0, 0, 0),
    2: (1, 0, 0),
    3: (0, 1, 0),
    4: (1, 1, 0),
    5: (0, 0, 1),
}

# The A/C register D inputs are these shadow-register output nodes.
SHADOW_NODES = tuple(f"RD.SH{i}" for i in range(4))

# Boot / configuration lines that may legally appear in Circuit.drivers.
BOOT_NODES = ("RESET", "ROM.PRG.D0", "ROM.PRG.D1", "ROM.PRG.D2", "ROM.PRG.LOAD")


def _require(condition, message):
    if not condition:
        raise AssertionError(message)


class RomDirectMachine(RomAnalogMachine):
    """ROM-addressed ring + relay adder + two-phase shadow datapath.

    Inherits the ROM, the ring, the compare chain, the operand mux, the
    no-seed RESET/start chain and the analog-clock contacts.  Adds the shadow
    register, the relay muxes and the LOAD gating that replace ``_execute``.
    """

    def __init__(self, program):
        if program not in PROGRAMS:
            raise AssertionError(f"unknown program: {program!r}")
        # _add_register() runs inside RomMachine.__init__ and uses these as the
        # register D nodes, so they must exist before super().__init__().
        self.shadow_q = list(SHADOW_NODES)
        # Carry nodes: the shadow carry is the adder carry-out captured in
        # phase E; the carry latch is its phase-W copy and feeds the adder
        # carry-in.  _wire_next() (run by super().__init__) reads carry_q, so
        # the names must exist first.
        self.shadow_carry_q = "RD.SHC.q"
        self.carry_q = "RD.CARRY.q"
        # RomMachine.__init__ validates the bank against rom_machine.PROGRAMS
        # and stores its spec.  Banks 4 and 5 exist only in this module's
        # table, so construct with a bank the shared module knows and then
        # install the real program and spec -- without mutating the shared
        # table.  _build_rom() (run by super) already reads the local tables,
        # so the dummy bank only satisfies the inherited validation.
        base_program = program if program in _rom_machine.PROGRAMS else 1
        super().__init__(base_program)
        self.program = program
        self.spec = PROGRAMS[program]

        # The inherited select switch (ROM.P0/P1 on ROM.SEL0/SEL1) is replaced
        # by the relay-held bank register built in _build_rom(); drop the two
        # now-dead relays so they are not counted or solved.
        for relay in self.p_relays:
            self.circuit.relays.remove(relay)
        self.p_relays = []

        self._build_shadow()
        self._build_control_relays()
        self._build_carry()
        self._build_a_input()
        self._build_load_gating()

    # -- relay-held program bank and the four-bank ROM ----------------------

    def _build_program_register(self):
        """3-bit bank register: three transparent D latches sharing LOAD.

        They are configuration latches, not machine memory: RESET does not
        clear them and the harness loads them before boot.
        """
        self.program_d = ("ROM.PRG.D0", "ROM.PRG.D1", "ROM.PRG.D2")
        self.program_load = "ROM.PRG.LOAD"
        self.program_q = ("ROM.PRG.Q0", "ROM.PRG.Q1", "ROM.PRG.Q2")
        self.circuit.use(*self.program_d, self.program_load, *self.program_q)
        self.program_latch = []
        for i, (d, q) in enumerate(zip(self.program_d, self.program_q)):
            d_latch(self.circuit, d, self.program_load, q, f"RD.PRG.bit{i}")
            self.program_latch.append(
                next(
                    rel
                    for rel in self.circuit.relays
                    if rel.name == f"RD.PRG.bit{i}.latch.K"
                )
            )

    def load_program(self, program):
        """Pulse the bank register with the program number (configuration)."""
        bits = SELECT[program]
        for node, bit in zip(self.program_d, bits):
            self.circuit.drive(node, bit)
        self.circuit.drive(self.program_load, 1)
        self.settle()
        self.circuit.drive(self.program_load, 0)
        self.settle()

    def _build_rom(self):
        """One relay per (address, bank, word bit); bank select = register Q.

        ``rom_machine.py`` drives its bank contacts from two relays on the
        ``ROM.SEL0/1`` switch nodes.  Here the contacts read the Q nodes of the
        bank register directly, so the bank is a relay level during the run.
        """
        self._build_program_register()

        self.control = {field: f"ROM.CTRL.{field}" for field in FIELDS}
        self.circuit.use(*self.control.values())
        bank_q = self.program_latch
        self.rom_cells = []

        for state in STATES:
            addr = f"ROM.ADDR.{state}"
            self.circuit.use(addr)
            self.k_relays[state].contact("NO", VCC, addr)

            for program in PROGRAMS:
                sel = f"ROM.ROWSEL.{state}.{program}"
                self.circuit.use(sel)
                previous = addr
                bits = SELECT[program]
                for j, (latch, bit) in enumerate(zip(bank_q, bits)):
                    nxt = sel if j == len(bits) - 1 else f"{sel}.mid{j}"
                    self.circuit.use(nxt)
                    latch.contact("NO" if bit else "NC", previous, nxt)
                    previous = nxt

                word = WORDS[program][state]
                for field in FIELDS:
                    cell = self.circuit.add_relay(
                        f"ROM.C.{state}.{program}.{field}", sel, GND
                    )
                    line = self.control[field]
                    if word.get(field, 0):
                        cell.contact("NO", VCC, line)
                    else:
                        cell.contact("NO", line, GND)
                    self.rom_cells.append(cell)

        self.rom_addresses = len(STATES)
        self.rom_banks = len(PROGRAMS)

    # -- registers: D comes from the shadow, never from Python --------------

    def _add_register(self, name):
        d_nodes = list(self.shadow_q)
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

    # -- the two-phase interlock --------------------------------------------

    def _build_shadow(self):
        """4-bit shadow/result register: transparent in E (STEP = 1)."""
        for i, sum_node in enumerate(self.s_nodes):
            d_latch_reset(
                self.circuit,
                sum_node,
                self.step_node,
                self.shadow_q[i],
                f"RD.SH{i}",
                self.rst_relay,
            )

    def _wire_next(self):
        """Ring next-state wiring with a carry-based branch condition.

        This is ``rom_machine._wire_next`` with ``CMP`` replaced by

            COND = BRANCH_ON_CARRY ? carry-latch Q : CMP

        so BRANCH returns to ALU while COND is 0 and goes on to OUT when COND
        is 1.  COND is a relay level (RD.BCOND), never a Python decision.
        """
        k, n = self.k_relays, self.n_relays

        # Carry-branch select and the condition mux.
        self.boc_relay = self.circuit.add_relay(
            "RD.BOC.K", self.control["BRANCH_ON_CARRY"], GND
        )
        self.bcond = "RD.BCOND.coil"
        self.circuit.use(self.bcond)
        self.bcond_relay = self.circuit.add_relay("RD.BCOND.K", self.bcond, GND)
        self.boc_relay.contact("NO", self.carry_q, self.bcond)
        self.boc_relay.contact("NC", self.cmp.coil_a, self.bcond)

        k["LDI_A"].contact("NO", VCC, n["LDI_C"].coil_a)
        k["LDI_C"].contact("NO", VCC, n["ALU"].coil_a)

        # BRANCH: back to ALU while COND = 0, on to OUT when COND = 1.
        mid = self.circuit.new_node("ROM.N.ALU.mid")
        k["BRANCH"].contact("NO", VCC, mid)
        self.bcond_relay.contact("NC", mid, n["ALU"].coil_a)

        k["ALU"].contact("NO", VCC, n["INC"].coil_a)
        k["INC"].contact("NO", VCC, n["BRANCH"].coil_a)

        mid = self.circuit.new_node("ROM.N.OUT.mid")
        k["BRANCH"].contact("NO", VCC, mid)
        self.bcond_relay.contact("NO", mid, n["OUT"].coil_a)

        # HLT = OUT or HLT (self-holding).
        node = n["HLT"].coil_a
        k["OUT"].contact("NO", VCC, node)
        k["HLT"].contact("NO", VCC, node)

    def _build_carry(self):
        """Carry latch, its phase-E shadow and the gated carry-in.

        Shadow carry (phase E): a D latch enabled by STEP, so it captures the
        adder carry-out while the registers hold.

        Carry latch (phase W): a D latch whose D is the held shadow carry and
        whose EN is ``STEP.NC AND A_LOAD AND ALU_ADD``.  It therefore loads in
        the same phase as the A register write and only for a real ALU add;
        INC (C_LOAD, ALU_ADD) and the loads leave it holding.  The adder
        carry-in reads its Q, but the adder output only feeds the (held)
        shadow, so no ``A := A + n`` combinational loop forms.
        """
        # Shadow carry: captures the adder carry-out in phase E.
        d_latch_reset(
            self.circuit,
            self.cout,
            self.step_node,
            self.shadow_carry_q,
            "RD.SHC",
            self.rst_relay,
        )

        # CIN_EN = A_LOAD AND ALU_ADD (the ALU row of the word).
        cin_en = "RD.CIN_EN"
        mid = self.circuit.new_node("RD.CIN_EN.mid")
        self.circuit.use(cin_en)
        self.a_load_relay.contact("NO", VCC, mid)
        self.alu_add_relay.contact("NO", mid, cin_en)
        self.a_load_relay.contact("NC", cin_en, GND)
        self.alu_add_relay.contact("NC", cin_en, GND)
        self.cin_en_relay = self.circuit.add_relay("RD.CIN_EN.K", cin_en, GND)

        # Adder carry-in = CIN_EN ? carry-latch Q : GND.
        self.cin_en_relay.contact("NO", self.carry_q, self.cin)
        self.cin_en_relay.contact("NC", self.cin, GND)

        # Carry load = phase W AND CIN_EN.
        carry_en = "RD.CARRY.en"
        mid = self.circuit.new_node("RD.CARRY.en.mid")
        self.circuit.use(carry_en)
        self.cin_en_relay.contact("NO", VCC, mid)
        self.step_relay.contact("NC", mid, carry_en)
        self.cin_en_relay.contact("NC", carry_en, GND)
        self.step_relay.contact("NO", carry_en, GND)

        # Carry latch: loads the shadow carry in phase W with the A write.
        d_latch_reset(
            self.circuit,
            self.shadow_carry_q,
            carry_en,
            self.carry_q,
            "RD.CARRY",
            self.rst_relay,
        )

    def _build_control_relays(self):
        """Relay copies of the ROM control lines used by the muxes."""
        self.a_load_relay = self.circuit.add_relay(
            "RD.A_LOAD.K", self.control["A_LOAD"], GND
        )
        self.c_load_relay = self.circuit.add_relay(
            "RD.C_LOAD.K", self.control["C_LOAD"], GND
        )
        self.alu_add_relay = self.circuit.add_relay(
            "RD.ALU_ADD.K", self.control["ALU_ADD"], GND
        )

        # INC is a relay level too: C_LOAD AND ALU_ADD.
        inc = "RD.INC"
        mid = self.circuit.new_node("RD.INC.mid")
        self.circuit.use(inc)
        self.c_load_relay.contact("NO", VCC, mid)
        self.alu_add_relay.contact("NO", mid, inc)
        self.c_load_relay.contact("NC", inc, GND)
        self.alu_add_relay.contact("NC", inc, GND)
        self.inc_relay = self.circuit.add_relay("RD.INC.K", inc, GND)

    def _build_a_input(self):
        """Adder A input: INC ? C.q : (ALU_ADD ? A.q : GND), all contacts."""
        for i, target in enumerate(self.a_nodes):
            a_q = self.regs["A"][2][i]
            c_q = self.regs["C"][2][i]
            mid = self.circuit.new_node(f"RD.AIN{i}.mid")

            self.alu_add_relay.contact("NO", a_q, mid)
            self.alu_add_relay.contact("NC", mid, GND)

            self.inc_relay.contact("NO", c_q, target)
            self.inc_relay.contact("NC", mid, target)

    def _build_load_gating(self):
        """A/C LOAD = decoded control line AND phase W (STEP = 0)."""
        for name, control in (
            ("A", self.a_load_relay),
            ("C", self.c_load_relay),
        ):
            load = self.regs[name][1]
            mid = self.circuit.new_node(f"RD.{name}LOAD.mid")
            control.contact("NO", VCC, mid)
            self.step_relay.contact("NC", mid, load)
            control.contact("NC", load, GND)
            self.step_relay.contact("NO", load, GND)

    # -- no Python datapath routing -----------------------------------------

    def _execute(self):
        """The datapath is relay-wired; there is nothing for Python to route."""
        return None

    # -- reset --------------------------------------------------------------

    def memory_relays(self):
        """Every latch RESET must clear, including the shadow and carry."""
        names = super().memory_relays()
        names.extend(f"RD.SH{i}.latch.K" for i in range(4))
        names.append("RD.SHC.latch.K")
        names.append("RD.CARRY.latch.K")
        return names

    def reset(self):
        """Load the bank into the relay register, then boot with RESET."""
        if self.result is not None:
            raise AssertionError("reset() must start from an unsolved circuit")
        self.load_program(self.program)
        return self.assert_reset()

    # -- one analog period: W then E ---------------------------------------

    def _period(self):
        """One analog period: commit the current state (W), then advance (E).

        Returns the state that was committed, so the trace can be labelled
        with the executed state rather than the state the ring moved into.
        """
        state = self._state()

        # Phase W: the shadow is committed; the master bank loads the next
        # state while the slave K bank keeps the current state.
        if self._settle_step(True, True) != 0:
            raise AssertionError("phase W did not release STEP")

        # LDI_A must really be clocked: its A_LOAD is active in its commit
        # phase.  This is the property the old E-then-W ordering lost.
        if state == "LDI_A":
            if self._level(self.control["A_LOAD"]) != 1:
                raise AssertionError("LDI_A was not clocked (A_LOAD inactive)")
            self.ldi_a_clocked = True

        a_after = self.read_register("A")
        c_after = self.read_register("C")

        # Phase E: the NC opening.  The ring copies master -> slave and the
        # shadow captures the adder sum for the state just entered.
        if self._settle_step(True, False) != 1:
            raise AssertionError("analog STEP event did not assert STEP")
        a_now = self.read_register("A")
        c_now = self.read_register("C")
        if (a_now, c_now) != (a_after, c_after):
            raise AssertionError(
                f"phase E changed registers: "
                f"{(a_after, c_after)} -> {(a_now, c_now)}"
            )
        self.pulses += 1
        return state

    def _record_committed(self, period, t, state, verbose=False):
        """Record the row for the state whose instruction just committed."""
        a = self.read_register("A")
        c = self.read_register("C")
        self.trace.append((state, a, c))
        if state == "OUT":
            self.out = a
        if verbose:
            print(
                f"p{period:02d} t={t * 1e3:9.4f} ms  {state:<6} A={a:2d} C={c:2d}"
            )

    def run_analog(self, periods, verbose=False):
        """Run until HLT, one analog period per committed instruction state."""
        if not periods:
            raise ValueError("need at least one analog period")

        self.trace = []
        self.times = []
        self.out = None
        self.pulses = 0
        self.ldi_a_clocked = False

        period = 0
        t = 0.0
        while True:
            if period >= len(periods):
                raise AssertionError(
                    f"analog period supply exhausted after {period} periods"
                )
            state = self._state()
            t_open = t
            committed = self._period()
            if committed != state:
                raise AssertionError(
                    f"committed {committed} while ring held {state}"
                )
            self.times.append(t_open)
            self._record_committed(period, t_open, committed, verbose)
            t += periods[period]
            period += 1
            if committed == "HLT":
                break

        self.periods = period
        self.total_time = t
        return self.trace


# ---------------------------------------------------------------------------
# Checks
# ---------------------------------------------------------------------------


def _inject_seed(machine, value):
    """A deterministic, arbitrary (not necessarily legal) latch state."""
    v = value

    def nxt():
        nonlocal v
        v = (v * 1103515245 + 12345) & 0x7FFFFFFF
        return v

    return {name: bool(nxt() & 1) for name in machine.memory_relays()}


def emulate_overflow(program):
    """Plain Python model of the carry-latched fifth program.

    Mirrors the corrected relay ring exactly, one state per period starting
    at LDI_A: LDI_A -> LDI_C -> ALU -> INC -> BRANCH -> (ALU | OUT) -> HLT.
    LDI_A loads A=0 (its ROM operand, no ALU add, carry-in gated off).
    ALU computes ``A = A + operand + carry`` and updates the carry latch from
    the 5-bit total; INC bumps C and leaves the carry latch alone; BRANCH
    returns to ALU while carry == 0 and goes to OUT otherwise.
    """
    spec = PROGRAMS[program]
    a = c = carry = 0
    out = None
    rows = []
    state = "LDI_A"
    while True:
        if state == "LDI_A":
            a = 0  # A_LOAD of operand 0, no ALU add, carry-in gated off
        elif state == "LDI_C":
            c = spec["init_c"]
        elif state == "ALU":
            total = a + spec["alu_const"] + carry
            a = total & 0xF
            carry = (total >> 4) & 1
        elif state == "INC":
            c = (c + 1) & 0xF
        elif state == "OUT":
            out = a
        rows.append((state, a, c))
        if state == "HLT":
            return rows, out, carry, c
        if state == "LDI_A":
            state = "LDI_C"
        elif state == "LDI_C":
            state = "ALU"
        elif state == "ALU":
            state = "INC"
        elif state == "INC":
            state = "BRANCH"
        elif state == "BRANCH":
            state = "ALU" if carry == 0 else "OUT"
        elif state == "OUT":
            state = "HLT"


def emulate(program):
    """Plain Python model of a non-carry program, using the local table."""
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


def check_program(program, periods):
    machine = RomDirectMachine(program)

    # Construction builds relays only: no driver, no solved state, no seed.
    if machine.circuit.drivers:
        raise AssertionError(
            f"construction already drives nodes: {sorted(machine.circuit.drivers)}"
        )
    if machine.result is not None:
        raise AssertionError("construction already solved/seeded the circuit")

    machine.reset()  # no latch seed is passed anywhere

    # Only the boot lines may be Python-driven...
    extra = set(machine.circuit.drivers) - set(BOOT_NODES)
    if extra:
        raise AssertionError(f"Python still steers datapath nodes: {sorted(extra)}")
    # ...and never a register D input or LOAD line.
    datapath_nodes = set()
    for name in ("A", "C"):
        d_nodes, load, _q = machine.regs[name]
        datapath_nodes.update(d_nodes)
        datapath_nodes.add(load)
    clash = datapath_nodes & set(machine.circuit.drivers)
    if clash:
        raise AssertionError(f"register inputs driven from Python: {sorted(clash)}")
    # The bank is relay-held: the SEL switch nodes are never driven.
    sel_driven = {"ROM.SEL0", "ROM.SEL1"} & set(machine.circuit.drivers)
    if sel_driven:
        raise AssertionError(f"SEL nodes driven from Python: {sorted(sel_driven)}")

    trace = machine.run_analog(periods)

    spec = PROGRAMS[program]
    final_carry = _bit(machine.result, machine.carry_q)
    if spec.get("branch_on_carry"):
        expected, expected_out, expected_carry, expected_c = emulate_overflow(
            program
        )
    else:
        expected, expected_out = emulate(program)
        expected_carry = 0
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
    if final_carry != expected_carry:
        raise AssertionError(
            f"program {program}: final carry={final_carry}, "
            f"want {expected_carry}"
        )
    if spec.get("branch_on_carry") and machine.read_register("C") != expected_c:
        raise AssertionError(
            f"program {program}: final C={machine.read_register('C')}, "
            f"want {expected_c}"
        )

    if machine.periods != len(trace):
        raise AssertionError(f"{machine.periods} periods for {len(trace)} trace rows")
    if abs(machine.total_time - sum(periods[: machine.periods])) > 1e-12:
        raise AssertionError("total time is not the sum of the analog periods")
    return machine


def _shared_table_state():
    return tuple(_rom_machine.PROGRAMS), tuple(_rom_machine.WORDS)


def _assert_rom_machine_untouched(stage):
    """rom_machine's program tables must still be the original three banks."""
    programs, words = _shared_table_state()
    if programs != (1, 2, 3) or words != (1, 2, 3):
        raise AssertionError(
            f"{stage}: rom_machine tables changed: "
            f"programs={programs} words={words}"
        )
    if len(_rom_machine.PROGRAMS) != 3 or len(_rom_machine.WORDS) != 3:
        raise AssertionError(f"{stage}: rom_machine table length changed")
    if programs != _ROM_PROGRAMS_AT_IMPORT or words != _ROM_WORDS_AT_IMPORT:
        raise AssertionError(f"{stage}: rom_machine tables differ from import time")
    for program, states in _rom_machine.WORDS.items():
        if tuple(states) != STATES:
            raise AssertionError(f"{stage}: bank {program} states changed")
        for state, word in states.items():
            if set(word) != set(_rom_machine.FIELDS):
                raise AssertionError(
                    f"{stage}: bank {program} state {state} word fields changed"
                )


def _check_reimport_idempotent():
    """Import this module a second time, then reload it: tables must match."""
    import importlib
    import os
    import sys

    directory = os.path.dirname(os.path.abspath(__file__))
    name = "rom_direct_machine"
    added = directory not in sys.path
    if added:
        sys.path.insert(0, directory)
    previous = sys.modules.pop(name, None)
    try:
        module = importlib.import_module(name)
        first = (module.PROGRAMS, module.WORDS)
        module = importlib.reload(module)
        second = (module.PROGRAMS, module.WORDS)
        imported = (module._ROM_PROGRAMS_AT_IMPORT, module._ROM_WORDS_AT_IMPORT)
    finally:
        sys.modules.pop(name, None)
        if previous is not None:
            sys.modules[name] = previous
        if added:
            sys.path.remove(directory)
    if first != second:
        raise AssertionError("re-importing rom_direct_machine changed its tables")
    if imported != ((1, 2, 3), (1, 2, 3)):
        raise AssertionError(f"re-import saw a changed rom_machine table: {imported}")


def run_tests():
    periods = measured_periods(Params(), 64)[0]

    # (0) Self-containment: the shared tables are untouched by importing,
    # instantiating and re-importing this module.
    _assert_rom_machine_untouched("before")
    _check_reimport_idempotent()
    _assert_rom_machine_untouched("after re-import")

    # (a) Reset from arbitrary injected latch states returns to the start.
    probe = RomDirectMachine(1)
    checked = 0
    for value in (1, 7, 42, 1234, 99991, 305419896, 271828182, 161803398):
        probe.assert_reset(_inject_seed(probe, value))
        checked += 1
    if checked != 8:
        raise AssertionError(f"checked {checked} injected states, want 8")
    print("RESET OK")

    # (b) Boot all five programs with NO latch seeds under the analog clock.
    machines = {}
    for program in PROGRAMS:
        machines[program] = check_program(program, periods)
        print(f"PROGRAM {program} MATCH")
    print("NO SEEDS")
    for program in PROGRAMS:
        if not machines[program].ldi_a_clocked:
            raise AssertionError(f"program {program}: LDI_A was never clocked")
    print("LDI_A CLOCKED")
    print("CLOCK SOURCE ANALOG")
    print("DIRECT DATAPATH")
    _assert_rom_machine_untouched("after instantiation")
    print("SELF CONTAINED")
    print("ROM DIRECT OK")

    # (c) Timing from the physical clock.
    ref = analyze(Params())
    print(f"PERIOD {ref.period * 1e3:.4f} ms")

    # (d) Every run must have built the same circuit and the same 5-bank ROM.
    relays = len(machines[1].circuit.relays)
    for program in PROGRAMS:
        if len(machines[program].circuit.relays) != relays:
            raise AssertionError("the programs built different circuits")
    first = machines[1]
    print(f"ROM SIZE {first.rom_addresses}x{WORD_BITS}x{first.rom_banks}")
    print(f"ROM CELLS {len(first.rom_cells)}")
    print(f"TOTAL RELAYS {relays}")
    return 0


def run_demo(program):
    periods = measured_periods(Params(), 64)[0]
    machine = RomDirectMachine(program)
    machine.reset()
    machine.run_analog(periods, verbose=True)
    spec = PROGRAMS[program]
    if spec.get("branch_on_carry"):
        carry = _bit(machine.result, machine.carry_q)
        c = machine.read_register("C")
        print(
            f"{spec['name']} {spec['result']} = {machine.out}"
            f" (carry={carry}, C={c})"
        )
    else:
        print(f"{spec['name']} {spec['result']} = {machine.out}")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--test", action="store_true", help="run all five programs")
    group.add_argument(
        "--run", type=int, choices=tuple(PROGRAMS), help="trace one program"
    )
    args = parser.parse_args(argv)

    if args.test:
        return run_tests()
    return run_demo(args.run)


if __name__ == "__main__":
    raise SystemExit(main())
