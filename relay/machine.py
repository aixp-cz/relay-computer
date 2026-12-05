#!/usr/bin/env python3
"""Relay memory and a 4-bit accumulator machine, on top of relay.py.

Part 1 - contact-level memory
    sr_latch    a self-holding relay latch (reset dominant)
    d_latch     an SR latch whose set/reset inputs are gated by EN
    register4   four D latches sharing one LOAD line

Part 2 - accumulator machine
    the relay.py adder is the 4-bit datapath, two 4-bit relay registers
    hold A (accumulator) and C (counter), and a Python micro-control
    clocks one instruction at a time.

Only the standard library is used.  Run from the repository root:

    python relay/machine.py --test
    python relay/machine.py --run
"""

from __future__ import annotations

import argparse
import itertools

from relay import (
    GND,
    VCC,
    Circuit,
    SolveResult,
    UnionFind,
    build_adder,
)

# ---------------------------------------------------------------------------
# Seeded solver
# ---------------------------------------------------------------------------


def solve_from(circuit, seed=None, max_iter=200):
    """The fixed point of relay.solve(), starting from a given relay state.

    relay.solve() always starts with every relay released.  That is right
    for combinational logic, but a latch holding its value is a second
    fixed point that can only be reached from the held state, so memory
    tests need a seeded start.  The iteration below is relay.solve()'s:
    union the closed contacts and the drivers, energise a relay when VCC
    reaches one coil terminal and GND the other, stop on a fixed point or
    on a repeated state (oscillation).
    """
    order = [relay.name for relay in circuit.relays]
    states = {name: False for name in order}
    if seed:
        for name, value in seed.items():
            if name in states:
                states[name] = bool(value)
    history = [dict(states)]
    seen = {tuple(states[name] for name in order): 0}

    for iteration in range(1, max_iter + 1):
        uf = UnionFind()
        for node, level in circuit.drivers.items():
            uf.union(node, VCC if level else GND)
        for relay in circuit.relays:
            energized = states[relay.name]
            for contact in relay.contacts:
                closed = (contact.kind == "NO" and energized) or (
                    contact.kind == "NC" and not energized
                )
                if closed:
                    uf.union(contact.a, contact.b)

        new_states = {}
        for relay in circuit.relays:
            a, b = relay.coil_a, relay.coil_b
            a_vcc = uf.connected(a, VCC)
            a_gnd = uf.connected(a, GND)
            b_vcc = uf.connected(b, VCC)
            b_gnd = uf.connected(b, GND)
            new_states[relay.name] = (a_vcc and b_gnd) or (b_vcc and a_gnd)

        if new_states == states:
            return SolveResult(True, False, iteration - 1, states, history, uf)

        key = tuple(new_states[name] for name in order)
        if key in seen:
            history.append(dict(new_states))
            return SolveResult(False, True, iteration, new_states, history, uf)

        seen[key] = iteration
        states = new_states
        history.append(dict(states))

    return SolveResult(False, False, max_iter, states, history, uf)


# ---------------------------------------------------------------------------
# Small helpers
# ---------------------------------------------------------------------------


def _require(condition, message):
    if not condition:
        raise AssertionError(message)


def _bit(result, node):
    level = result.level(node)
    if level not in (0, 1):
        raise AssertionError(f"node {node} has no valid logic level: {level!r}")
    return level


def _word(result, nodes):
    return sum(_bit(result, node) << i for i, node in enumerate(nodes))


def _bits(value, width=4):
    return [(value >> i) & 1 for i in range(width)]


# ---------------------------------------------------------------------------
# Part 1: relay memory
# ---------------------------------------------------------------------------


def sr_latch(circuit, s, r, q, prefix):
    """Reset-dominant self-holding SR latch.

    Relays
        <p>.S   coil S-GND
        <p>.R   coil R-GND
        <p>.K   coil X-GND          the memory relay

    Contacts
        S.NO : VCC - P              set pulls the common node P up
        K.NO : VCC - P              hold: K keeps P pulled up itself
        R.NC : P   - X              reset opens the only path to the coil
        K.NO : VCC - Q              buffered read-out of the stored bit
        K.NC : Q   - GND

    With R=1 the coil loses its supply no matter what S or the hold
    contact do, so reset wins when both inputs are 1.
    """
    s_relay = circuit.add_relay(f"{prefix}.S", s, GND)
    r_relay = circuit.add_relay(f"{prefix}.R", r, GND)
    x = f"{prefix}.x"
    p = f"{prefix}.p"
    circuit.use(x, p)
    k = circuit.add_relay(f"{prefix}.K", x, GND)

    s_relay.contact("NO", VCC, p)
    k.contact("NO", VCC, p)
    r_relay.contact("NC", p, x)
    k.contact("NO", VCC, q)
    k.contact("NC", q, GND)
    circuit.use(s, r, q)


def d_latch(circuit, d, en, q, prefix):
    """Transparent D latch: Q follows D while EN=1 and holds while EN=0.

    D and EN are sensed by two relays whose contacts gate the S and R
    inputs of an SR latch:

        VCC - D.NO - EN.NO - S      set when D and EN
        VCC - D.NC - EN.NO - R      reset when not D and EN

    With EN=0 both S and R float, so the SR latch holds its value.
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

    sr_latch(circuit, s, r, q, f"{prefix}.latch")


def register4(circuit, d_nodes, load, q_nodes, prefix):
    """Four D latches sharing one LOAD line (a 4-bit level-clocked register)."""
    for i, (d, q) in enumerate(zip(d_nodes, q_nodes)):
        d_latch(circuit, d, load, q, f"{prefix}.bit{i}")


def _latch_seed(prefix, held):
    return {f"{prefix}.K": bool(held)}


def test_sr_latch():
    circuit = Circuit()
    s, r, q = "S", "R", "Q"
    circuit.use(s, r, q)
    sr_latch(circuit, s, r, q, "sr")

    cases = 0
    for s_bit, r_bit, held in itertools.product((0, 1), (0, 1), (0, 1)):
        circuit.drive(s, s_bit)
        circuit.drive(r, r_bit)
        result = solve_from(circuit, _latch_seed("sr", held))
        _require(
            result.converged,
            f"SR latch S={s_bit} R={r_bit} held={held}: no convergence",
        )
        if r_bit:
            want = 0  # reset dominant
        elif s_bit:
            want = 1
        else:
            want = held
        got = _bit(result, q)
        _require(
            got == want,
            f"SR latch S={s_bit} R={r_bit} held={held}: got {got}, want {want}",
        )
        cases += 1
    _require(cases == 8, f"SR latch: expected 8 cases, ran {cases}")
    print("LATCH OK")


def test_d_latch():
    circuit = Circuit()
    d, en, q = "D", "EN", "Q"
    circuit.use(d, en, q)
    d_latch(circuit, d, en, q, "dl")

    cases = 0
    for d_bit, en_bit, held in itertools.product((0, 1), (0, 1), (0, 1)):
        circuit.drive(d, d_bit)
        circuit.drive(en, en_bit)
        result = solve_from(circuit, _latch_seed("dl.latch", held))
        _require(
            result.converged,
            f"D latch D={d_bit} EN={en_bit} held={held}: no convergence",
        )
        want = d_bit if en_bit else held
        got = _bit(result, q)
        _require(
            got == want,
            f"D latch D={d_bit} EN={en_bit} held={held}: got {got}, want {want}",
        )
        cases += 1
    _require(cases == 8, f"D latch: expected 8 cases, ran {cases}")
    print("D_LATCH OK")


def test_register():
    circuit = Circuit()
    d_nodes = [f"D{i}" for i in range(4)]
    q_nodes = [f"Q{i}" for i in range(4)]
    load = "LOAD"
    circuit.use(*d_nodes, *q_nodes, load)
    register4(circuit, d_nodes, load, q_nodes, "reg")

    state = None

    def settle(label):
        nonlocal state
        result = solve_from(circuit, state)
        _require(result.converged, f"register {label}: no convergence")
        state = result.states
        return result

    for value in range(16):
        for node, bit in zip(d_nodes, _bits(value)):
            circuit.drive(node, bit)
        circuit.drive(load, 1)
        got = _word(settle(f"load {value}"), q_nodes)
        _require(got == value, f"register load {value}: got {got}")

        circuit.drive(load, 0)
        got = _word(settle(f"hold {value}"), q_nodes)
        _require(got == value, f"register hold {value}: got {got}")

        for other in range(16):
            for node, bit in zip(d_nodes, _bits(other)):
                circuit.drive(node, bit)
            got = _word(settle(f"hold {value} with D={other}"), q_nodes)
            _require(
                got == value,
                f"register hold {value} with D={other}: got {got}",
            )
    print("REGISTER OK")


# ---------------------------------------------------------------------------
# Part 2: accumulator machine
#
# The clock and the control unit are Python.  Every arithmetic operation
# really runs through the relay adder, and every register write really runs
# through the relay register (seeded with the previous relay state, so the
# latches hold between cycles).  A relay sequencer would replace the Python
# clock later.
# ---------------------------------------------------------------------------

REG_NAMES = ("A", "C")


class AccumulatorMachine:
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
        self.regs = {}
        for name in REG_NAMES:
            self._add_register(name)
        self.register_relays = len(self.circuit.relays) - self.adder_relays
        self.carry = 0
        self.result = None

    def _add_register(self, name):
        d_nodes = [f"{name}.d{i}" for i in range(4)]
        q_nodes = [f"{name}.q{i}" for i in range(4)]
        load = f"{name}.load"
        self.circuit.use(*d_nodes, *q_nodes, load)
        register4(self.circuit, d_nodes, load, q_nodes, f"{name}reg")
        self.regs[name] = (d_nodes, load, q_nodes)

    def _settle(self):
        seed = self.result.states if self.result is not None else None
        self.result = solve_from(self.circuit, seed)
        _require(self.result.converged, "machine circuit did not converge")

    def read_register(self, name):
        return _word(self.result, self.regs[name][2])

    def energized_relays(self):
        return sum(1 for value in self.result.states.values() if value)

    def adder(self, a, b, cin):
        """One trip through the relay adder: returns (sum, carry out)."""
        for node, bit in zip(self.a_nodes, _bits(a)):
            self.circuit.drive(node, bit)
        for node, bit in zip(self.b_nodes, _bits(b)):
            self.circuit.drive(node, bit)
        self.circuit.drive(self.cin, cin)
        self._settle()
        return _word(self.result, self.s_nodes), _bit(self.result, self.cout)

    def load(self, name, value):
        """Clock one 4-bit register: LOAD high, then low again (it holds)."""
        d_nodes, load, _ = self.regs[name]
        for node, bit in zip(d_nodes, _bits(value)):
            self.circuit.drive(node, bit)
        self.circuit.drive(load, 1)
        self._settle()
        self.circuit.drive(load, 0)
        self._settle()

    def boot(self, a, c):
        """Power on (all latches released) and load the initial register values."""
        self._settle()
        self.load("A", a)
        self.load("C", c)


def _instruction_text(op):
    if op[0] in ("LDI", "ADD"):
        return f"{op[0]} {op[1]}"
    if op[0] == "DEC":
        return f"DEC {op[1]}"
    if op[0] == "JNZ":
        return f"JNZ {op[1]} {op[2]}"
    return op[0]


def run_program(machine, program, trace=False):
    """Execute until HLT.  Returns (OUT value, rows of (pc, text, A, C, relays))."""
    pc = 0
    steps = 0
    out = None
    rows = []
    while True:
        steps += 1
        _require(steps <= 1000, "program did not halt")
        op = program[pc]
        text = _instruction_text(op)
        next_pc = pc + 1
        halted = op[0] == "HLT"

        if op[0] == "LDI":
            machine.load("A", op[1])
        elif op[0] == "ADD":
            total, cout = machine.adder(machine.read_register("A"), op[1], machine.carry)
            machine.load("A", total)
            machine.carry = cout
        elif op[0] == "DEC":
            # reg - 1 mod 16 = reg + 15 (carry in 0)
            total, _ = machine.adder(machine.read_register(op[1]), 15, 0)
            machine.load(op[1], total)
        elif op[0] == "JNZ":
            if machine.read_register(op[1]) != 0:
                next_pc = op[2]
        elif op[0] == "OUT":
            out = machine.read_register("A")
        elif not halted:
            raise ValueError(f"unknown instruction {op!r}")

        row = (
            pc,
            text,
            machine.read_register("A"),
            machine.read_register("C"),
            machine.energized_relays(),
        )
        rows.append(row)
        if trace:
            print(
                f"PC={row[0]:02d}  {row[1]:<10}  A={row[2]:2d}  C={row[3]:2d}"
                f"  relays={row[4]}"
            )
        if halted:
            return out, rows
        pc = next_pc


def emulate(program, init_c, max_steps=1000):
    """Plain Python model of the same machine, used to check the relay run."""
    a, c, carry, pc = 0, init_c, 0, 0
    out = None
    rows = []
    for _ in range(max_steps):
        op = program[pc]
        text = _instruction_text(op)
        next_pc = pc + 1
        halted = op[0] == "HLT"

        if op[0] == "LDI":
            a = op[1]
        elif op[0] == "ADD":
            total = a + op[1] + carry
            a, carry = total & 0xF, (total >> 4) & 1
        elif op[0] == "DEC":
            if op[1] == "A":
                a = (a - 1) & 0xF
            else:
                c = (c - 1) & 0xF
        elif op[0] == "JNZ":
            value = a if op[1] == "A" else c
            if value != 0:
                next_pc = op[2]
        elif op[0] == "OUT":
            out = a
        elif not halted:
            raise ValueError(f"unknown instruction {op!r}")

        rows.append((pc, text, a, c))
        if halted:
            return out, rows
        pc = next_pc
    raise AssertionError("emulation did not halt")


def multiply_program(m=3, n=5):
    """A = m * n by repeated addition; the counter C is preloaded with n."""
    program = [
        ("LDI", 0),      # 0: A = 0
        ("ADD", m),      # 1: A = A + m + carry
        ("DEC", "C"),    # 2: C = C - 1
        ("JNZ", "C", 1),  # 3: repeat while C != 0
        ("OUT",),        # 4
        ("HLT",),        # 5
    ]
    return program, n


def run_tests():
    test_sr_latch()
    test_d_latch()
    test_register()

    program, init_c = multiply_program()
    machine = AccumulatorMachine()
    machine.boot(0, init_c)
    out, rows = run_program(machine, program)

    expected_out, expected_rows = emulate(program, init_c)
    _require(
        out == expected_out,
        f"program: relay machine OUT={out}, emulation OUT={expected_out}",
    )
    got_rows = [row[:4] for row in rows]
    _require(
        got_rows == expected_rows,
        f"program trace differs:\n  relay: {got_rows}\n  python: {expected_rows}",
    )
    print(f"PROGRAM OK {out}")
    print(
        f"TOTAL RELAYS {len(machine.circuit.relays)}"
        f" (adder {machine.adder_relays} + registers {machine.register_relays})"
    )


def run_demo():
    program, init_c = multiply_program()
    machine = AccumulatorMachine()
    machine.boot(0, init_c)
    out, _ = run_program(machine, program, trace=True)
    print(f"3 * 5 = {out}")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--test", action="store_true", help="run exhaustive tests")
    group.add_argument("--run", action="store_true", help="trace 3 * 5")
    args = parser.parse_args(argv)

    if args.test:
        run_tests()
        return 0
    return run_demo()


if __name__ == "__main__":
    raise SystemExit(main())
