#!/usr/bin/env python3
"""Full relay machine: the sequencer's control lines directly drive the datapath.

This module removes the Python value routing that ``sequencer.py`` still does.
The state ring, the branch logic and the control decode are the ones from
``sequencer.py``; on top of them every adder input, every register D input and
every register LOAD line is now a relay contact.

Two-phase STEP
--------------
One instruction is executed in two clock phases, driven by the Python clock
node ``FM.PHASE`` (the clock itself is still Python, the data path is not):

    phase E (PHASE=0, relay FM.P released)
        The 5-bit shadow register is transparent (SHADOW_LOAD=1) and captures
        the adder sum plus carry-out.  The A/C register LOAD lines are held at
        0, so no register can change while the adder settles.

    phase W (PHASE=1, relay FM.P energised)
        The shadow register holds (SHADOW_LOAD=0).  A or C loads from the
        shadow Q nodes, and the carry latch loads the shadow carry.  The adder
        inputs are still wired from the register Q nodes, but the adder output
        now only reaches a held shadow register, so no combinational loop
        ``A := A + 3`` can form.

Interlock (option a of the task): a shadow/result register captures the adder
sum during E and the A/C registers load from it during W.  The switch is made
by relay contacts of FM.P, never by Python.

Only the standard library is used.  Run from the repository root:

    python relay/full_machine.py --test
    python relay/full_machine.py --run
"""

from __future__ import annotations

import argparse

from machine import d_latch, emulate, multiply_program, solve_from
from relay import GND, VCC
from sequencer import PROGRAM_PC, RelaySequencer, STATES


def _bit(result, node):
    level = result.level(node)
    if level not in (0, 1):
        raise AssertionError(f"node {node} has no logic level: {level!r}")
    return level


def _word(result, nodes):
    return sum(_bit(result, node) << i for i, node in enumerate(nodes))


class FullMachine(RelaySequencer):
    """Sequencer ring + relay-wired two-phase accumulator datapath.

    Reuses ``RelaySequencer`` for the state ring, the JNZ branch and the
    LDI_EN / ADD_EN / DEC_EN / A_LOAD / C_LOAD / HALT decode, then replaces
    every Python datapath drive with contacts:

    * adder A input:  A.q for ADD, C.q for DEC, GND otherwise
    * adder B input:  3 for ADD, 15 for DEC, GND otherwise
    * adder carry in: the carry latch for ADD, GND otherwise
    * A D input:      shadow sum for ADD, GND for LDI
    * C D input:      shadow sum for DEC
    * A/C LOAD:       the decoded control line gated by phase W
    * carry latch:    the shadow carry, loaded on ADD during W
    """

    def __init__(self):
        super().__init__()
        self.result = None
        self.phase_node = "FM.PHASE"
        self.circuit.use(self.phase_node)
        self.phase_relay = self.circuit.add_relay("FM.P", self.phase_node, GND)

        self.shadow_q = [f"FM.SH.s{i}" for i in range(4)]
        self.shadow_carry_q = "FM.SH.carry"
        self.shadow_load = "FM.SHADOW_LOAD"
        self.carry_q = "FM.CARRY.q"
        self.carry_load = "FM.CARRY_LOAD"
        self.circuit.use(
            *self.shadow_q,
            self.shadow_carry_q,
            self.shadow_load,
            self.carry_q,
            self.carry_load,
        )

        self._build_shadow()
        self._build_carry()
        self._build_datapath()
        self._build_load_gating()

    # -- construction --------------------------------------------------------

    def _build_shadow(self):
        """5-bit shadow register: adder sum + carry-out, enabled in phase E."""
        for i, sum_node in enumerate(self.machine.s_nodes):
            d_latch(
                self.circuit,
                sum_node,
                self.shadow_load,
                self.shadow_q[i],
                f"FM.SH{i}",
            )
        d_latch(
            self.circuit,
            self.machine.cout,
            self.shadow_load,
            self.shadow_carry_q,
            "FM.SHcarry",
        )

        # SHADOW_LOAD = not PHASE (E): VCC through FM.P.NC, GND through FM.P.NO.
        self.phase_relay.contact("NC", VCC, self.shadow_load)
        self.phase_relay.contact("NO", self.shadow_load, GND)

    def _build_carry(self):
        """Carry latch: loaded from the shadow carry on ADD during phase W."""
        d_latch(
            self.circuit,
            self.shadow_carry_q,
            self.carry_load,
            self.carry_q,
            "FM.CARRY",
        )
        k_add = self.k_relays["ADD"]
        mid = self.circuit.new_node("FM.CARRY_LOAD.mid")
        self.circuit.use(mid)
        self.phase_relay.contact("NO", VCC, mid)
        k_add.contact("NO", mid, self.carry_load)
        self.phase_relay.contact("NC", self.carry_load, GND)
        k_add.contact("NC", self.carry_load, GND)

    def _build_datapath(self):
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

        # C D input: shadow sum for DEC.
        for i, d_node in enumerate(self.machine.regs["C"][0]):
            k_dec.contact("NO", self.shadow_q[i], d_node)

    def _build_load_gating(self):
        """A/C LOAD = decoded state line AND phase W."""
        a_load = self.machine.regs["A"][1]
        c_load = self.machine.regs["C"][1]
        self.phase_relay.contact("NO", "SEQ.A_LOAD", a_load)
        self.phase_relay.contact("NC", a_load, GND)
        self.phase_relay.contact("NO", "SEQ.C_LOAD", c_load)
        self.phase_relay.contact("NC", c_load, GND)

    # -- solving -------------------------------------------------------------

    def settle(self, seed=None, max_iter=500):
        if seed is None:
            seed = self.result.states if self.result is not None else None
        result = solve_from(self.circuit, seed, max_iter=max_iter)
        if not result.converged:
            kind = "oscillated" if result.oscillated else "did not converge"
            raise AssertionError(f"full machine {kind}")
        self.result = result
        self.machine.result = result
        return result

    def set_phase(self, phase):
        self.circuit.drive(self.phase_node, phase)
        self.settle()

    def pulse_step(self):
        self.circuit.drive(self.step_node, 1)
        self.settle()
        self.circuit.drive(self.step_node, 0)
        self.settle()

    def boot(self, init_c):
        """Power on with A=0, C=init_c and the ring seeded to LDI.

        The C value is a power-on preset of the relay register latches (a test
        harness seed, like machine.boot); after this every register update goes
        through relay contacts.
        """
        self.circuit.drive(self.step_node, 0)
        self.circuit.drive(self.phase_node, 0)
        seed = {"SEQ.K.LDI.K": True}
        for i in range(4):
            if (init_c >> i) & 1:
                seed[f"Creg.bit{i}.latch.K"] = True
        self.result = None
        self.settle(seed)
        if self._state() != "LDI":
            raise AssertionError(f"ring did not power on in LDI: {self._state()}")
        if self.machine.read_register("A") != 0:
            raise AssertionError("A did not power on at 0")
        if self.machine.read_register("C") != init_c:
            raise AssertionError(
                f"C powered on at {self.machine.read_register('C')}, want {init_c}"
            )

    # -- running -------------------------------------------------------------

    def run(self, verbose=False):
        """Execute until HLT, one E/W pair per instruction, checking phases."""
        held_a = self.machine.read_register("A")
        held_c = self.machine.read_register("C")
        self.trace = []
        self.phase_checks = 0

        while True:
            state = self._state()
            ctrl = self._control()

            # Phase E: evaluate the adder into the shadow, registers frozen.
            self.set_phase(0)
            a_e = self.machine.read_register("A")
            c_e = self.machine.read_register("C")
            if (a_e, c_e) != (held_a, held_c):
                raise AssertionError(
                    f"phase E changed registers in {state}: "
                    f"{(held_a, held_c)} -> {(a_e, c_e)}"
                )
            shadow = _word(self.result, self.shadow_q)
            shadow_carry = _bit(self.result, self.shadow_carry_q)
            self.phase_checks += 1

            # Phase W: commit the shadow into the selected register.
            self.set_phase(1)
            a_w = self.machine.read_register("A")
            c_w = self.machine.read_register("C")
            if ctrl["A_LOAD"] and a_w != shadow:
                raise AssertionError(f"A loaded {a_w}, shadow held {shadow}")
            if ctrl["C_LOAD"] and c_w != shadow:
                raise AssertionError(f"C loaded {c_w}, shadow held {shadow}")
            if not ctrl["A_LOAD"] and a_w != a_e:
                raise AssertionError(f"A changed without A_LOAD in {state}")
            if not ctrl["C_LOAD"] and c_w != c_e:
                raise AssertionError(f"C changed without C_LOAD in {state}")
            if ctrl["ADD_EN"]:
                carry_w = _bit(self.result, self.carry_q)
                if carry_w != shadow_carry:
                    raise AssertionError(
                        f"carry loaded {carry_w}, shadow held {shadow_carry}"
                    )
            self.phase_checks += 1

            held_a, held_c = a_w, c_w
            row = (state, a_w, c_w, self.machine.energized_relays())
            self.trace.append(row)
            if verbose:
                print(f"{state:<4} A={a_w:2d} C={c_w:2d} relays={row[3]}")

            if state == "OUT":
                self.out = a_w
            if state == "HLT":
                return self.trace

            # Back to E (so no LOAD is active while the ring advances), pulse.
            self.set_phase(0)
            self.pulse_step()


# ---------------------------------------------------------------------------
# Checks and demo
# ---------------------------------------------------------------------------


def stress_carry():
    """Manual ADD sequence with A=15: 4-bit wrap and the latched carry."""
    fm = FullMachine()
    fm.boot(0)
    seed = {f"SEQ.K.{name}.K": name == "ADD" for name in STATES}
    for i in range(4):
        seed[f"Areg.bit{i}.latch.K"] = True  # A = 15
    seed["FM.CARRY.latch.K"] = False
    fm.result = None
    fm.settle(seed)
    if fm._state() != "ADD":
        raise AssertionError(f"stress ring is in {fm._state()}, want ADD")

    fm.set_phase(0)
    if fm.machine.read_register("A") != 15:
        raise AssertionError("stress setup did not hold A=15")
    shadow = _word(fm.result, fm.shadow_q)
    shadow_carry = _bit(fm.result, fm.shadow_carry_q)
    if (shadow, shadow_carry) != (2, 1):
        raise AssertionError(f"15+3 shadow is {shadow}/{shadow_carry}, want 2/1")

    fm.set_phase(1)
    a1 = fm.machine.read_register("A")
    carry1 = _bit(fm.result, fm.carry_q)
    if (a1, carry1) != (2, 1):
        raise AssertionError(f"15+3 gave A={a1} carry={carry1}, want 2/1")

    # The latched carry is the next ADD's carry in: 2 + 3 + 1 = 6, carry 0.
    fm.set_phase(0)
    shadow2 = _word(fm.result, fm.shadow_q)
    shadow_carry2 = _bit(fm.result, fm.shadow_carry_q)
    if (shadow2, shadow_carry2) != (6, 0):
        raise AssertionError(f"2+3+1 shadow is {shadow2}/{shadow_carry2}, want 6/0")

    fm.set_phase(1)
    a2 = fm.machine.read_register("A")
    carry2 = _bit(fm.result, fm.carry_q)
    if (a2, carry2) != (6, 0):
        raise AssertionError(f"2+3+1 gave A={a2} carry={carry2}, want 6/0")

    print(
        f"CARRY STRESS OK 15+3 -> A={a1} carry={carry1}; "
        f"2+3+1 -> A={a2} carry={carry2}"
    )


def run_tests():
    program, init_c = multiply_program()
    fm = FullMachine()
    fm.boot(init_c)
    trace = fm.run()

    final_a = fm.machine.read_register("A")
    final_c = fm.machine.read_register("C")
    if not (final_a == 15 and final_c == 0 and fm.out == 15):
        raise AssertionError(
            f"final A={final_a} C={final_c} OUT={fm.out}, expected 15/0/15"
        )

    clock_nodes = {fm.step_node, fm.phase_node}
    extra = set(fm.circuit.drivers) - clock_nodes
    if extra:
        raise AssertionError(f"Python still steers datapath nodes: {sorted(extra)}")
    print(f"DIRECT DATAPATH OK {final_a}")

    if fm.phase_checks < 2 * len(trace):
        raise AssertionError("not every state went through both phases")
    print("PHASES OK")

    expected = [(PROGRAM_PC[pc], a, c) for pc, _text, a, c in emulate(program, init_c)[1]]
    mine = [(state, a, c) for state, a, c, _ in trace]
    if mine != expected:
        raise AssertionError(
            f"control trace differs:\n  relay:  {mine}\n  python: {expected}"
        )
    print("TRACE MATCH")

    print(f"TOTAL RELAYS {len(fm.circuit.relays)}")

    stress_carry()


def run_demo():
    _program, init_c = multiply_program()
    fm = FullMachine()
    fm.boot(init_c)
    fm.run(verbose=True)
    print(f"3 * 5 = {fm.out}")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--test", action="store_true", help="run the machine checks")
    group.add_argument("--run", action="store_true", help="trace 3 * 5")
    args = parser.parse_args(argv)

    if args.test:
        run_tests()
        return 0
    return run_demo()


if __name__ == "__main__":
    raise SystemExit(main())
