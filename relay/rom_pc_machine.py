#!/usr/bin/env python3
"""ROM machine addressed by a real relay program counter and address decoder.

``rom_direct_machine.py`` still addresses its instruction ROM with a one-hot
state ring: one SR-latch cell per instruction state, and the ring token *is*
the ROM row select.  This module replaces that ring with a stored-program
front end:

    PC        a 3-bit relay register (``reset_machine.d_latch_reset`` cells)
              holding the instruction address 0..6
    PCN       a 3-bit master register that latches the *next* PC during phase W
    DECODER   a 3-to-7 one-hot decoder made only of PC contacts; it drives the
              ROM row-select lines
    ROM WORD  the 16-bit word of ``rom_direct_machine`` plus a 3-bit branch
              target (BT0..BT2), so a taken branch loads the PC instead of
              incrementing it

Everything else is kept from ``rom_direct_machine.py``: the direct two-phase
E/W datapath (shadow register, carry latch), the relay-held program bank, the
analog buzzer clock, the no-seed RESET/start, and the five programs.

Two-phase clock and the PC
--------------------------
The analog buzzer / edge detector still produces STEP (NC opening = phase E,
rest of the period = phase W).  One period executes one instruction:

    phase W (STEP = 0)
        A/C commit the shadow captured in the previous E.  The PC holds the
        instruction address, so the ROM word of that instruction is stable.
        PCN latches the next address:
            next = TAKEN ? branch_target : PC + 1
        A/C LOAD = control AND STEP.NC, exactly as in rom_direct_machine.

    phase E (STEP = 1)
        PC copies PCN (``PC.load = STEP AND NOT HLT``), the address decoder
        follows, and the transparent shadow captures the adder sum for the
        *new* instruction.  A/C LOAD is 0, so no register changes.

PCN is what makes this race free.  If the PC latches were enabled directly
during the whole E phase, ``D = PC + 1`` would ripple through them while the
enable stayed high.  PCN is loaded in W (``PCN.load = STEP.NC``) and the PC
only copies the frozen PCN in E, the same master/slave split the old ring used
for its M and K banks.

Relay PC contacts
-----------------
* PC bit latches: ``PC.bit{i}.latch.K`` with Q nodes ``PC.q{i}``.
* Increment network (combinational, from the PC latch contacts):
      n0 = ~p0
      n1 = p0 xor p1
      n2 = p2 xor (p0 and p1)          (p0 and p1 is ``RD.PC.C12``)
* Next-address mux, per bit: ``TAKEN.NO -> BT{i}`` and ``TAKEN.NC -> n{i}``.
* PC load: ``VCC - STEP.NO - HLT.NC - PC.load`` with pull-downs STEP.NC and
  HLT.NO, so the PC advances once per E phase and freezes on HALT.
* PCN load: ``VCC - STEP.NC - PCN.load`` with a STEP.NO pull-down.

Address decoder contacts
------------------------
For address ``a`` (bits b0 b1 b2) the row line ``ROM.ADDR.a`` is
``VCC - p0(b0) - p1(b1) - p2(b2) - ROM.ADDR.a`` (NO for a 1 bit, NC for a 0
bit) with one opposite-polarity pull-down contact per bit.  Exactly one row is
high for any PC value 0..6; PC value 7 selects no row, which is unreachable
because HALT freezes the PC at 6.

Boot / configuration drivers
----------------------------
Python only drives configuration, never datapath or clock:

    RESET         reset line (asserted, then released)
    ROM.PRG.D0    program bank bit 0
    ROM.PRG.D1    program bank bit 1
    ROM.PRG.D2    program bank bit 2
    ROM.PRG.LOAD  bank-register load pulse

``ROM.SEL0`` / ``ROM.SEL1`` are never driven (the bank is relay-held), the
step node is never driven (the analog clock is frozen by the solver), and no
register D input or LOAD line is ever driven.

Only the standard library is used.  Run from the repository root:

    python relay/rom_pc_machine.py --test
    python relay/rom_pc_machine.py --run 1
    python relay/rom_pc_machine.py --run 2
    python relay/rom_pc_machine.py --run 3
    python relay/rom_pc_machine.py --run 4
    python relay/rom_pc_machine.py --run 5
"""

from __future__ import annotations

import argparse

from analog_clock import Params, analyze
from analog_computer import measured_periods
from machine import _bit, _word
from relay import GND, VCC
from reset_machine import d_latch_reset
import rom_direct_machine as _rdm
from rom_direct_machine import RomDirectMachine

# The five programs and the program-bank encoding are shared, read-only.
PROGRAMS = _rdm.PROGRAMS
SELECT = _rdm.SELECT

# The instruction word: the 16 bits of rom_direct_machine (which already adds
# BRANCH_ON_CARRY) plus a 3-bit branch target.
FIELDS = _rdm.FIELDS + ("BT0", "BT1", "BT2")
WORD_BITS = len(FIELDS)  # 19

# Stored-program layout: 7 instruction addresses (a 3-bit PC, 0..6).
ADDRESSES = tuple(range(7))
HLT_ADDR = 6

PC_BITS = 3
PC_D = tuple(f"PC.d{i}" for i in range(PC_BITS))
PC_Q = tuple(f"PC.q{i}" for i in range(PC_BITS))
PC_LOAD = "PC.load"

PCN_Q = tuple(f"PCN.q{i}" for i in range(PC_BITS))
PCN_D = tuple(f"PCN.d{i}" for i in range(PC_BITS))
PCN_LOAD = "PCN.load"

BOOT_NODES = ("RESET", "ROM.PRG.D0", "ROM.PRG.D1", "ROM.PRG.D2", "ROM.PRG.LOAD")


def _bits(value, width=4):
    return [(value >> i) & 1 for i in range(width)]


def _program_words(spec):
    """The instruction word at every address for one program.

    The instruction sequence is the classic seven-state loop, now stored as a
    program instead of being hard-wired into a ring:

        0 LDI_A   A = 0
        1 LDI_C   C = init_c
        2 ALU     A = A + operand   (or C = C + 1 for the INC row)
        3 INC     C = C + 1
        4 BRANCH  taken -> 2, else fall through to 5
        5 OUT
        6 HLT

    The branch is a loop-back branch: it is taken while the loop condition is
    still false, i.e. while ``C != compare`` (programs 1-4) or while the carry
    latch is clear (program 5).  The condition source is the ROM
    BRANCH_ON_CARRY bit; the CMP constant is the existing CMP0..3 field.
    """
    words = {}
    compare = spec.get("compare", 0)
    for addr in ADDRESSES:
        word = {field: 0 for field in FIELDS}
        if addr == 0:
            word["A_LOAD"] = 1
        elif addr == 1:
            word["C_LOAD"] = 1
            for i, bit in enumerate(_bits(spec["init_c"])):
                word[f"OP{i}"] = bit
        elif addr == 2:
            word["A_LOAD"] = 1
            word["ALU_ADD"] = 1
            if spec["use_c"]:
                word["OP_SRC_C"] = 1
            else:
                for i, bit in enumerate(_bits(spec["alu_const"])):
                    word[f"OP{i}"] = bit
        elif addr == 3:
            word["C_LOAD"] = 1
            word["ALU_ADD"] = 1
            word["OP0"] = 1
        elif addr == 4:
            word["BRANCH"] = 1
            for i, bit in enumerate(_bits(compare)):
                word[f"CMP{i}"] = bit
            for i, bit in enumerate(_bits(2, 3)):  # branch target = ALU (2)
                word[f"BT{i}"] = bit
            if spec.get("branch_on_carry"):
                word["BRANCH_ON_CARRY"] = 1
        elif addr == 5:
            word["OUT"] = 1
        elif addr == 6:
            word["HLT"] = 1
        words[addr] = word
    return words


WORDS = {program: _program_words(spec) for program, spec in PROGRAMS.items()}


def _operand(word):
    return sum(word[f"OP{i}"] << i for i in range(4))


def emulate(program):
    """Plain Python model of the stored-program machine.

    Mirrors the relay datapath exactly: the adder A-input mux, the operand mux,
    the gated carry-in, the shadow commit and the carry latch.  Returns
    ``(rows, out)`` with ``rows`` the (PC, A, C) trace after each instruction.
    """
    a = c = carry = 0
    pc = 0
    out = None
    rows = []
    while True:
        word = WORDS[program][pc]
        if word["A_LOAD"]:
            if word["ALU_ADD"]:
                operand = c if word["OP_SRC_C"] else _operand(word)
                total = a + operand + carry
                a = total & 0xF
                carry = (total >> 4) & 1
            else:
                a = _operand(word)
        elif word["C_LOAD"]:
            if word["ALU_ADD"]:
                c = (c + 1) & 0xF
            else:
                c = _operand(word)
        elif word["OUT"]:
            out = a
        rows.append((pc, a, c))
        if word["HLT"]:
            return rows, out, carry, c
        if word["BRANCH"]:
            if word["BRANCH_ON_CARRY"]:
                taken = carry == 0
            else:
                compare = sum(word[f"CMP{i}"] << i for i in range(4))
                taken = c != compare
            target = sum(word[f"BT{i}"] << i for i in range(3))
            pc = target if taken else pc + 1
        else:
            pc += 1


class RomPcMachine(RomDirectMachine):
    """Relay PC + 3-to-7 decoder + the direct two-phase datapath.

    The ring latches that ``RomDirectMachine`` inherits from ``RomMachine`` are
    built during ``super().__init__`` and then removed: they are replaced by
    the PC/PCN registers built by the overridden ``_build_rom`` and
    ``_wire_next``.  The datapath (shadow, carry, A/C gating, operand mux,
    compare chain, analog clock, reset chain) is inherited unchanged.
    """

    def __init__(self, program):
        super().__init__(program)

        # Drop the one-hot ring latches (K, M) and next-state relays (N).  They
        # have no contacts left: _wire_next / _wire_master / _wire_slave /
        # _build_start are overridden below and never reference them.
        self.circuit.relays = [
            relay
            for relay in self.circuit.relays
            if not relay.name.startswith(("ROM.K.", "ROM.M.", "ROM.N."))
        ]
        self.k_relays = {}
        self.k_sr = {}
        self.m_relays = {}
        self.m_sr = {}
        self.n_relays = {}

        self.pc_loads = 0
        self.pc_increments = 0
        self.decoder_checks = 0

    # -- the stored-program front end ---------------------------------------

    def _build_rom(self):
        """Program bank register + PC latches + decoder + 19-bit ROM cells."""
        self._build_program_register()

        self.control = {field: f"ROM.CTRL.{field}" for field in FIELDS}
        self.circuit.use(*self.control.values())

        self._build_pc()
        self._build_decoder()

        bank_q = self.program_latch
        self.rom_cells = []
        for addr in ADDRESSES:
            row = f"ROM.ADDR.{addr}"
            for program in PROGRAMS:
                sel = f"ROM.ROWSEL.{addr}.{program}"
                self.circuit.use(sel)
                previous = row
                bits = SELECT[program]
                for j, (latch, bit) in enumerate(zip(bank_q, bits)):
                    nxt = sel if j == len(bits) - 1 else f"{sel}.mid{j}"
                    self.circuit.use(nxt)
                    latch.contact("NO" if bit else "NC", previous, nxt)
                    previous = nxt

                word = WORDS[program][addr]
                for field in FIELDS:
                    cell = self.circuit.add_relay(
                        f"ROM.C.{addr}.{program}.{field}", sel, GND
                    )
                    line = self.control[field]
                    if word.get(field, 0):
                        cell.contact("NO", VCC, line)
                    else:
                        cell.contact("NO", line, GND)
                    self.rom_cells.append(cell)

        self.rom_addresses = len(ADDRESSES)
        self.rom_banks = len(PROGRAMS)

    def _build_pc(self):
        """3-bit PC: D latches with reset, D = PCN Q, EN = PC.load."""
        self.circuit.use(*PC_D, PC_LOAD, *PC_Q)
        self.pc_latch = []
        for i, q in enumerate(PC_Q):
            d_latch_reset(
                self.circuit,
                PCN_Q[i],
                PC_LOAD,
                q,
                f"PC.bit{i}",
                self.rst_relay,
            )
            self.pc_latch.append(
                next(
                    rel
                    for rel in self.circuit.relays
                    if rel.name == f"PC.bit{i}.latch.K"
                )
            )

    def _build_decoder(self):
        """3-to-7 one-hot decoder: series pull-up + one pull-down per bit."""
        for addr in ADDRESSES:
            row = f"ROM.ADDR.{addr}"
            self.circuit.use(row)
            bits = [(addr >> i) & 1 for i in range(PC_BITS)]
            previous = VCC
            for i, bit in enumerate(bits):
                nxt = row if i == PC_BITS - 1 else self.circuit.new_node(
                    f"ROM.ADDR.{addr}.m{i}"
                )
                self.circuit.use(nxt)
                self.pc_latch[i].contact("NO" if bit else "NC", previous, nxt)
                previous = nxt
            for i, bit in enumerate(bits):
                self.pc_latch[i].contact("NC" if bit else "NO", row, GND)

    def _wire_next(self):
        """Branch taken logic, the increment network and the PC/PCN clocking."""
        p = self.pc_latch

        # -- sense relays for the branch condition -------------------------
        self.branch_relay = self.circuit.add_relay(
            "RD.BRANCH.K", self.control["BRANCH"], GND
        )
        self.boc_relay = self.circuit.add_relay(
            "RD.BOC.K", self.control["BRANCH_ON_CARRY"], GND
        )
        self.hlt_relay = self.circuit.add_relay(
            "RD.HLT.K", self.control["HLT"], GND
        )
        self.carry_sense = self.circuit.add_relay(
            "RD.CARRY.SENSE", self.carry_q, GND
        )

        # CMP is "C == compare"; the loop branch is taken while it is false.
        cmp_not = self.circuit.new_node("RD.CMPN")
        self.cmp.contact("NC", VCC, cmp_not)
        self.cmp.contact("NO", cmp_not, GND)

        carry_not = self.circuit.new_node("RD.CARRYN")
        self.carry_sense.contact("NC", VCC, carry_not)
        self.carry_sense.contact("NO", carry_not, GND)

        cond = self.circuit.new_node("RD.COND")
        self.boc_relay.contact("NO", carry_not, cond)
        self.boc_relay.contact("NC", cmp_not, cond)

        taken_mid = self.circuit.new_node("RD.TAKEN.mid")
        self.branch_relay.contact("NO", cond, taken_mid)
        self.branch_relay.contact("NC", taken_mid, GND)
        self.taken_relay = self.circuit.add_relay(
            "RD.TAKEN.K", taken_mid, GND
        )

        # -- PC + 1, as contacts on the PC latch relays --------------------
        incr = [None, None, None]
        incr[0] = self.circuit.new_node("RD.PCI.0")
        p[0].contact("NC", VCC, incr[0])
        p[0].contact("NO", incr[0], GND)

        incr[1] = self.circuit.new_node("RD.PCI.1")
        mid = self.circuit.new_node("RD.PCI.1.a")
        p[0].contact("NO", VCC, mid)
        p[1].contact("NC", mid, incr[1])
        mid = self.circuit.new_node("RD.PCI.1.b")
        p[0].contact("NC", VCC, mid)
        p[1].contact("NO", mid, incr[1])
        mid = self.circuit.new_node("RD.PCI.1.c")
        p[0].contact("NO", incr[1], mid)
        p[1].contact("NO", mid, GND)
        mid = self.circuit.new_node("RD.PCI.1.d")
        p[0].contact("NC", incr[1], mid)
        p[1].contact("NC", mid, GND)

        c12 = self.circuit.new_node("RD.PC.C12")
        mid = self.circuit.new_node("RD.PC.C12.a")
        p[0].contact("NO", VCC, mid)
        p[1].contact("NO", mid, c12)
        p[0].contact("NC", c12, GND)
        p[1].contact("NC", c12, GND)
        c12_relay = self.circuit.add_relay("RD.PC.C12.K", c12, GND)

        incr[2] = self.circuit.new_node("RD.PCI.2")
        mid = self.circuit.new_node("RD.PCI.2.a")
        c12_relay.contact("NO", VCC, mid)
        p[2].contact("NC", mid, incr[2])
        mid = self.circuit.new_node("RD.PCI.2.b")
        c12_relay.contact("NC", VCC, mid)
        p[2].contact("NO", mid, incr[2])
        mid = self.circuit.new_node("RD.PCI.2.c")
        c12_relay.contact("NO", incr[2], mid)
        p[2].contact("NO", mid, GND)
        mid = self.circuit.new_node("RD.PCI.2.d")
        c12_relay.contact("NC", incr[2], mid)
        p[2].contact("NC", mid, GND)

        # -- PCN master latches: next = TAKEN ? target : PC + 1 ------------
        self.circuit.use(*PCN_D, PCN_LOAD, *PCN_Q)
        for i in range(PC_BITS):
            self.taken_relay.contact("NO", self.control[f"BT{i}"], PCN_D[i])
            self.taken_relay.contact("NC", incr[i], PCN_D[i])
            d_latch_reset(
                self.circuit,
                PCN_D[i],
                PCN_LOAD,
                PCN_Q[i],
                f"PCN.bit{i}",
                self.rst_relay,
            )
        self.pcn_latch = [
            next(
                rel
                for rel in self.circuit.relays
                if rel.name == f"PCN.bit{i}.latch.K"
            )
            for i in range(PC_BITS)
        ]

        # -- clocking: PCN in W, PC in E (frozen on HALT) -------------------
        self.step_relay.contact("NC", VCC, PCN_LOAD)
        self.step_relay.contact("NO", PCN_LOAD, GND)

        mid = self.circuit.new_node("PC.load.mid")
        self.step_relay.contact("NO", VCC, mid)
        self.hlt_relay.contact("NC", mid, PC_LOAD)
        self.step_relay.contact("NC", PC_LOAD, GND)
        self.hlt_relay.contact("NO", PC_LOAD, GND)

    # The ring's master/slave/start chain has no counterpart: the PC is reset
    # to 0 and the program starts at address 0.
    def _wire_master(self):
        return None

    def _wire_slave(self):
        return None

    def _build_start(self):
        return None

    # -- reading -------------------------------------------------------------

    def read_pc(self):
        return _word(self.result, PC_Q)

    def _state(self):
        return self.read_pc()

    def _active_address(self):
        active = [
            addr
            for addr in ADDRESSES
            if self._level(f"ROM.ADDR.{addr}") == 1
        ]
        if len(active) != 1:
            raise AssertionError(f"address decoder is not one-hot: {active}")
        return active[0]

    # -- reset ---------------------------------------------------------------

    def memory_relays(self):
        names = []
        names.extend(f"PC.bit{i}.latch.K" for i in range(PC_BITS))
        names.extend(f"PCN.bit{i}.latch.K" for i in range(PC_BITS))
        for reg in ("A", "C"):
            for i in range(4):
                names.append(f"{reg}reg.bit{i}.latch.K")
        names.extend(f"RD.SH{i}.latch.K" for i in range(4))
        names.append("RD.SHC.latch.K")
        names.append("RD.CARRY.latch.K")
        return names

    def assert_reset(self, seed=None):
        self.circuit.drive(self.reset_node, 1)
        self.settle(seed)

        still_set = [n for n in self.memory_relays() if self.result.states[n]]
        if still_set:
            raise AssertionError(f"RESET did not clear latches: {still_set}")

        self.circuit.drive(self.reset_node, 0)
        self.settle()

        if self.read_pc() != 0:
            raise AssertionError(f"PC restarted at {self.read_pc()}, want 0")
        if self._active_address() != 0:
            raise AssertionError(
                f"decoder restarted at {self._active_address()}, want 0"
            )
        if self.read_register("A") != 0 or self.read_register("C") != 0:
            raise AssertionError(
                f"registers restarted at A={self.read_register('A')} "
                f"C={self.read_register('C')}, want 0/0"
            )
        return self.read_pc()

    # -- one analog period: W then E ---------------------------------------

    def _period(self):
        pc = self.read_pc()

        # Phase W: commit the current instruction, latch the next PC.
        if self._settle_step(True, True) != 0:
            raise AssertionError("phase W did not release STEP")
        if self.read_pc() != pc:
            raise AssertionError("PC moved during phase W")
        if self._active_address() != pc:
            raise AssertionError(
                f"decoder selected {self._active_address()} for PC {pc}"
            )
        a_after = self.read_register("A")
        c_after = self.read_register("C")

        # Phase E: PC copies PCN, shadow captures the new instruction's sum.
        if self._settle_step(True, False) != 1:
            raise AssertionError("analog STEP event did not assert STEP")
        if self._active_address() != self.read_pc():
            raise AssertionError("decoder does not follow the PC in phase E")
        self.decoder_checks += 2

        a_now = self.read_register("A")
        c_now = self.read_register("C")
        if (a_now, c_now) != (a_after, c_after):
            raise AssertionError(
                f"phase E changed registers: "
                f"{(a_after, c_after)} -> {(a_now, c_now)}"
            )

        new_pc = self.read_pc()
        if new_pc == pc:
            pass  # HALT froze the PC
        elif new_pc == pc + 1:
            self.pc_increments += 1
        else:
            self.pc_loads += 1

        self.pulses += 1
        return pc

    def _record_committed(self, period, t, pc, verbose=False):
        a = self.read_register("A")
        c = self.read_register("C")
        self.trace.append((pc, a, c))
        if self._level(self.control["OUT"]) == 1:
            self.out = a
        if verbose:
            print(f"p{period:02d} t={t * 1e3:9.4f} ms  PC={pc}  A={a:2d} C={c:2d}")

    def run_analog(self, periods, verbose=False):
        if not periods:
            raise ValueError("need at least one analog period")

        self.trace = []
        self.times = []
        self.out = None
        self.pulses = 0
        self.pc_loads = 0
        self.pc_increments = 0
        self.decoder_checks = 0

        period = 0
        t = 0.0
        while True:
            if period >= len(periods):
                raise AssertionError(
                    f"analog period supply exhausted after {period} periods"
                )
            pc = self._period()
            self.times.append(t)
            self._record_committed(period, t, pc, verbose)
            t += periods[period]
            period += 1
            if pc == HLT_ADDR:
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


def check_program(program, periods):
    machine = RomPcMachine(program)

    if machine.circuit.drivers:
        raise AssertionError(
            f"construction already drives nodes: {sorted(machine.circuit.drivers)}"
        )
    if machine.result is not None:
        raise AssertionError("construction already solved/seeded the circuit")

    machine.reset()  # no seed is passed anywhere

    extra = set(machine.circuit.drivers) - set(BOOT_NODES)
    if extra:
        raise AssertionError(f"Python still steers datapath nodes: {sorted(extra)}")

    datapath_nodes = set()
    for name in ("A", "C"):
        d_nodes, load, _q = machine.regs[name]
        datapath_nodes.update(d_nodes)
        datapath_nodes.add(load)
    clash = datapath_nodes & set(machine.circuit.drivers)
    if clash:
        raise AssertionError(f"register inputs driven from Python: {sorted(clash)}")
    if {"ROM.SEL0", "ROM.SEL1"} & set(machine.circuit.drivers):
        raise AssertionError("SEL nodes driven from Python")
    if machine.step_node in machine.circuit.drivers:
        raise AssertionError("the clock node is driven from Python")

    trace = machine.run_analog(periods)

    expected, expected_out, expected_carry, expected_c = emulate(program)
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
    spec = PROGRAMS[program]
    if spec.get("branch_on_carry"):
        final_carry = _bit(machine.result, machine.carry_q)
        if final_carry != expected_carry:
            raise AssertionError(
                f"program {program}: final carry={final_carry}, "
                f"want {expected_carry}"
            )
        if machine.read_register("C") != expected_c:
            raise AssertionError(
                f"program {program}: final C={machine.read_register('C')}, "
                f"want {expected_c}"
            )

    if machine.periods != len(trace):
        raise AssertionError(f"{machine.periods} periods for {len(trace)} trace rows")
    if abs(machine.total_time - sum(periods[: machine.periods])) > 1e-12:
        raise AssertionError("total time is not the sum of the analog periods")
    return machine


def run_tests():
    periods = measured_periods(Params(), 64)[0]

    # (a) Reset from arbitrary injected latch states returns to PC=0, A=C=0.
    probe = RomPcMachine(1)
    checked = 0
    for value in (1, 7, 42, 1234, 99991, 305419896, 271828182, 161803398):
        probe.assert_reset(_inject_seed(probe, value))
        checked += 1
    if checked != 8:
        raise AssertionError(f"checked {checked} injected states, want 8")
    print("RESET OK")

    # (b) All five programs, no latch seeds, analog clock.
    machines = {}
    for program in PROGRAMS:
        machines[program] = check_program(program, periods)
        print(f"PROGRAM {program} MATCH")
    print("NO SEEDS")
    print("CLOCK SOURCE ANALOG")
    print("DIRECT DATAPATH")

    # (c) The PC really incremented and really loaded a branch target, and the
    # decoder was one-hot in every phase of every run.
    loads = sum(m.pc_loads for m in machines.values())
    increments = sum(m.pc_increments for m in machines.values())
    if loads == 0:
        raise AssertionError("no branch ever loaded the PC")
    if increments == 0:
        raise AssertionError("the PC never incremented")
    if any(m.decoder_checks == 0 for m in machines.values()):
        raise AssertionError("address decoder was never checked")
    print("PC COUNTER")
    print("ADDRESS DECODER")
    print("ROM PC OK")

    # (d) Timing from the physical clock.
    ref = analyze(Params())
    print(f"PERIOD {ref.period * 1e3:.4f} ms")

    # (e) Every run must build the same circuit.
    relays = len(machines[1].circuit.relays)
    for program in PROGRAMS:
        if len(machines[program].circuit.relays) != relays:
            raise AssertionError("the programs built different circuits")
    print(f"ROM SIZE {machines[1].rom_addresses}x{WORD_BITS}x{machines[1].rom_banks}")
    print(f"ROM CELLS {len(machines[1].rom_cells)}")
    print(f"TOTAL RELAYS {relays}")
    return 0


def run_demo(program):
    periods = measured_periods(Params(), 64)[0]
    machine = RomPcMachine(program)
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
