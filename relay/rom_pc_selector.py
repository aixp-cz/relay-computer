#!/usr/bin/env python3
"""ROM PC machine whose program bank is a construction-time contact strap.

``rom_pc_machine.py`` still loads its 3-bit program bank into a relay register
from four Python-driven configuration nodes::

    ROM.PRG.D0, ROM.PRG.D1, ROM.PRG.D2, ROM.PRG.LOAD

This module removes those nodes completely.  The bank is a **strap**: three
relays (``RD.PRG.STRAP0..2``) whose coil terminal is wired to VCC (bit 1) or
GND (bit 0) when the machine is built.  A strap is a soldered jumper, not an
input -- there is no runtime driver and no switch contact at all.  Each test
machine is constructed with one bank selected, so every machine instance is
physically wired for exactly one program.

The strap relays' contacts produce the bank-bit levels ``ROM.PRG.Q0..2`` and
are also the contacts the ROM row-select chains read, exactly as the old
register's Q relays were read.  Because the strap is fixed at construction,
the bank can only change by rebuilding (re-soldering) the machine -- which is
the point: no node is ever driven from Python except RESET.

Everything else is inherited unchanged from ``rom_pc_machine.py``:

    PC        a 3-bit relay program counter (reset-capable D latches)
    PCN       a 3-bit master register holding the next PC
    DECODER   a contact-only 3-to-7 one-hot address decoder
    ROM WORD  19 bits per address (16 datapath bits + branch target)
    datapath  the direct two-phase E/W path (shadow, carry latch)
    clock     the analog buzzer / edge contacts, frozen per phase
    RESET     no-seed reset chain

Only the standard library is used.  Run from the repository root:

    python relay/rom_pc_selector.py --test
    python relay/rom_pc_selector.py --run 1
    python relay/rom_pc_selector.py --run 2
    python relay/rom_pc_selector.py --run 3
    python relay/rom_pc_selector.py --run 4
    python relay/rom_pc_selector.py --run 5
"""

from __future__ import annotations

import argparse

from analog_clock import Params, analyze
from analog_computer import measured_periods
from machine import _bit
from relay import GND, VCC
from rom_pc_machine import (
    PROGRAMS,
    SELECT,
    RomPcMachine,
    _inject_seed,
    emulate,
)

# The 3 bank bits.  The Q nodes are contact outputs of the strap relays; the
# strap relay names are the construction-time jumpers.
BANK_BITS = 3
BANK_Q = tuple(f"ROM.PRG.Q{i}" for i in range(BANK_BITS))
BANK_STRAP = tuple(f"RD.PRG.STRAP{i}" for i in range(BANK_BITS))

# The only nodes Python may ever drive: the reset line.  The clock is frozen
# by the solver (never driven) and the bank is strapped.
BOOT_NODES = ("RESET",)

# Prefixes that must never appear in Circuit.drivers.
PRG_PREFIX = "ROM.PRG"


class RomPcSelectorMachine(RomPcMachine):
    """``RomPcMachine`` whose program bank is a construction-time strap.

    The only overridden pieces are the bank construction, the (removed)
    runtime bank load and the boot sequence.  The PC, decoder, datapath,
    carry latch, clock and reset chain are inherited and unchanged.
    """

    def __init__(self, program):
        # ``_build_program_register`` runs inside super().__init__() while the
        # inherited constructor still holds the dummy base bank (banks 4 and 5
        # are local to rom_direct_machine), so remember the real bank first.
        self.bank = program
        super().__init__(program)

    # -- the strap -----------------------------------------------------------

    def _build_program_register(self):
        """Wire the bank as three strap relays (a jumper per bank bit).

        For bit ``i`` the coil is between a rail and GND:

            bit = 1   coil across VCC - GND   (jumper to VCC, relay energised)
            bit = 0   coil across GND - GND   (jumper to GND, relay released)

        The coil terminal is soldered to the rail at construction; it is a
        wire, not a driver.  NO/NC contacts turn the held bit into the level
        ``ROM.PRG.Q{i}`` and are the contacts the ROM row select reads.
        """
        bits = SELECT[self.bank]

        self.program_d = ()
        self.program_load = None
        self.program_q = BANK_Q
        self.circuit.use(*self.program_q)

        self.strap_relays = []
        for i, bit in enumerate(bits):
            rail = VCC if bit else GND
            relay = self.circuit.add_relay(BANK_STRAP[i], rail, GND)
            relay.contact("NO", VCC, self.program_q[i])
            relay.contact("NC", self.program_q[i], GND)
            self.strap_relays.append(relay)

        # The ROM row select reads these relays' contacts, exactly as it read
        # the old bank register's Q relays.
        self.program_latch = list(self.strap_relays)

    def load_program(self, program):
        """There is no runtime bank load: the bank is strapped."""
        raise AssertionError(
            "the program bank is strapped at construction; it cannot be loaded"
        )

    # -- boot ----------------------------------------------------------------

    def reset(self):
        """Boot with RESET only: no bank load, no seed."""
        if self.result is not None:
            raise AssertionError("reset() must start from an unsolved circuit")
        return self.assert_reset()


# ---------------------------------------------------------------------------
# Checks
# ---------------------------------------------------------------------------


def check_bank(machine):
    """The bank is held by contact/strap levels, not by a driver."""
    bits = SELECT[machine.bank]
    for i, bit in enumerate(bits):
        relay = machine.strap_relays[i]

        # The strap is a hard-wired coil terminal, not a driven node.
        if relay.coil_b != GND or relay.coil_a != (VCC if bit else GND):
            raise AssertionError(
                f"strap {i} is not hard-wired: coil=({relay.coil_a},"
                f" {relay.coil_b}), want ({VCC if bit else GND}, {GND})"
            )
        if relay.name in machine.circuit.drivers:
            raise AssertionError(f"strap {relay.name} is driven from Python")

        if machine.result.states[relay.name] != bool(bit):
            raise AssertionError(
                f"strap {i} holds {machine.result.states[relay.name]}, "
                f"want {bool(bit)}"
            )
        if machine._level(BANK_Q[i]) != bit:
            raise AssertionError(
                f"{BANK_Q[i]} = {machine._level(BANK_Q[i])}, want {bit}"
            )

    # At the active row exactly the strapped bank is selected.
    addr = machine._active_address()
    for program in PROGRAMS:
        level = machine.result.level(f"ROM.ROWSEL.{addr}.{program}")
        if program == machine.bank:
            if level != 1:
                raise AssertionError(
                    f"address {addr}: bank {program} row select = {level}, want 1"
                )
        elif level == 1:
            raise AssertionError(
                f"address {addr}: bank {program} row select is active, "
                f"but the strap selects {machine.bank}"
            )


def check_program(program, periods):
    machine = RomPcSelectorMachine(program)

    if machine.circuit.drivers:
        raise AssertionError(
            f"construction already drives nodes: {sorted(machine.circuit.drivers)}"
        )
    if machine.result is not None:
        raise AssertionError("construction already solved/seeded the circuit")

    machine.reset()  # no seed and no bank load

    drivers = set(machine.circuit.drivers)
    if drivers != set(BOOT_NODES):
        raise AssertionError(
            f"Circuit.drivers = {sorted(drivers)}, want only {list(BOOT_NODES)}"
        )
    prg = sorted(name for name in drivers if name.startswith(PRG_PREFIX))
    if prg:
        raise AssertionError(f"program-bank nodes driven from Python: {prg}")
    if {"ROM.SEL0", "ROM.SEL1"} & drivers:
        raise AssertionError("SEL nodes driven from Python")
    if machine.step_node in drivers:
        raise AssertionError("the clock node is driven from Python")

    datapath_nodes = set()
    for name in ("A", "C"):
        d_nodes, load, _q = machine.regs[name]
        datapath_nodes.update(d_nodes)
        datapath_nodes.add(load)
    clash = datapath_nodes & drivers
    if clash:
        raise AssertionError(f"register inputs driven from Python: {sorted(clash)}")

    check_bank(machine)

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

    # The bank is still the strapped one at HALT.
    check_bank(machine)
    return machine


def run_tests():
    periods = measured_periods(Params(), 64)[0]

    # (a) All five programs, no latch seeds, bank from the strap.
    machines = {}
    for program in PROGRAMS:
        machines[program] = check_program(program, periods)
        print(f"PROGRAM {program} MATCH")
    print("NO SEEDS")

    # (b) Reset from arbitrary injected latch states returns to PC=0, A=C=0.
    probe = RomPcSelectorMachine(1)
    checked = 0
    for value in (1, 7, 42, 1234, 99991, 305419896, 271828182, 161803398):
        probe.assert_reset(_inject_seed(probe, value))
        checked += 1
    if checked != 8:
        raise AssertionError(f"checked {checked} injected states, want 8")
    print("RESET OK")

    # (c) Every bank was selected by contacts, never by a driver.
    for program, machine in machines.items():
        if set(machine.circuit.drivers) != set(BOOT_NODES):
            raise AssertionError(f"program {program}: extra drivers")
        check_bank(machine)
    print("BANK FROM CONTACTS")

    # (d) The PC really incremented and really loaded a branch target, and the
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

    # (e) The datapath and clock are the inherited relay-wired ones.
    for machine in machines.values():
        if machine.step_node in machine.circuit.drivers:
            raise AssertionError("the clock node is driven from Python")
        for name in ("A", "C"):
            d_nodes, load, _q = machine.regs[name]
            if set(d_nodes) & set(machine.circuit.drivers):
                raise AssertionError("register D inputs driven from Python")
            if load in machine.circuit.drivers:
                raise AssertionError("register LOAD driven from Python")
    print("DIRECT DATAPATH")
    print("CLOCK SOURCE ANALOG")

    # (f) Timing from the physical clock.
    ref = analyze(Params())
    print(f"PERIOD {ref.period * 1e3:.4f} ms")

    # (g) Every run must build the same circuit.
    relays = len(machines[1].circuit.relays)
    for program in PROGRAMS:
        if len(machines[program].circuit.relays) != relays:
            raise AssertionError("the programs built different circuits")
    print(f"TOTAL RELAYS {relays}")
    print("ROM PC SELECTOR OK")
    return 0


def run_demo(program):
    periods = measured_periods(Params(), 64)[0]
    machine = RomPcSelectorMachine(program)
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
