#!/usr/bin/env python3
"""Contact-level relay simulator and a 4-bit ripple-carry adder.

Only the Python standard library is used.

Model
-----
A circuit is a set of named nodes.  VCC and GND are special nodes.  A relay
has a coil between two nodes and any number of normally-open (NO) or
normally-closed (NC) contacts.  Closed contacts are wires; coils and loads are
not conductive between their terminals.

For a given relay state the simulator builds a union-find over all nodes using
the closed contacts, then a relay is energized exactly when VCC reaches one
coil terminal and GND reaches the other.  The relay states are updated and the
process is repeated until nothing changes (or until an oscillation / the
iteration limit is detected).
"""

from __future__ import annotations

import argparse
import itertools
from dataclasses import dataclass

VCC = "VCC"
GND = "GND"


class UnionFind:
    """Small union-find over arbitrary hashable node names."""

    def __init__(self, nodes=()):
        self.parent = {}
        self.rank = {}
        for node in nodes:
            self.add(node)

    def add(self, node):
        if node not in self.parent:
            self.parent[node] = node
            self.rank[node] = 0

    def find(self, node):
        self.add(node)
        parent = self.parent[node]
        if parent != node:
            self.parent[node] = self.find(parent)
        return self.parent[node]

    def union(self, a, b):
        ra, rb = self.find(a), self.find(b)
        if ra == rb:
            return
        if self.rank[ra] < self.rank[rb]:
            ra, rb = rb, ra
        self.parent[rb] = ra
        if self.rank[ra] == self.rank[rb]:
            self.rank[ra] += 1

    def connected(self, a, b):
        return self.find(a) == self.find(b)


@dataclass
class Contact:
    kind: str  # "NO" or "NC"
    a: str
    b: str


class Relay:
    def __init__(self, name, coil_a, coil_b):
        self.name = name
        self.coil_a = coil_a
        self.coil_b = coil_b
        self.contacts = []

    def contact(self, kind, a, b):
        if kind not in ("NO", "NC"):
            raise ValueError(f"unknown contact kind: {kind}")
        self.contacts.append(Contact(kind, a, b))
        return self


@dataclass
class Load:
    name: str
    a: str
    b: str


class Circuit:
    def __init__(self):
        self.relays = []
        self.loads = []
        # A driver ties an input node to VCC (1) or GND (0).  It is a test
        # harness wire, not part of the relay logic itself.
        self.drivers = {}
        self._nodes = {VCC, GND}
        self._counter = 0

    def use(self, *nodes):
        self._nodes.update(nodes)
        return nodes[0] if len(nodes) == 1 else nodes

    def new_node(self, prefix="n"):
        while True:
            self._counter += 1
            name = f"{prefix}{self._counter}"
            if name not in self._nodes:
                self._nodes.add(name)
                return name

    def add_relay(self, name, coil_a, coil_b):
        if any(relay.name == name for relay in self.relays):
            raise ValueError(f"duplicate relay name: {name}")
        relay = Relay(name, coil_a, coil_b)
        self.relays.append(relay)
        self.use(coil_a, coil_b)
        return relay

    def add_load(self, name, a, b):
        load = Load(name, a, b)
        self.loads.append(load)
        self.use(a, b)
        return load

    def drive(self, node, level):
        if level not in (0, 1):
            raise ValueError("driver level must be 0 or 1")
        self.drivers[node] = level
        self.use(node)


def _all_nodes(circuit):
    nodes = {VCC, GND}
    nodes.update(circuit.drivers)
    for relay in circuit.relays:
        nodes.add(relay.coil_a)
        nodes.add(relay.coil_b)
        for contact in relay.contacts:
            nodes.add(contact.a)
            nodes.add(contact.b)
    for load in circuit.loads:
        nodes.add(load.a)
        nodes.add(load.b)
    return nodes


@dataclass
class SolveResult:
    converged: bool
    oscillated: bool
    iterations: int
    states: dict
    history: list
    uf: UnionFind

    def level(self, node):
        """Return 1, 0, None (floating) or 'SHORT' for a node."""
        to_vcc = self.uf.connected(node, VCC)
        to_gnd = self.uf.connected(node, GND)
        if to_vcc and to_gnd:
            return "SHORT"
        if to_vcc:
            return 1
        if to_gnd:
            return 0
        return None

    def lit(self, load):
        a_vcc = self.uf.connected(load.a, VCC)
        a_gnd = self.uf.connected(load.a, GND)
        b_vcc = self.uf.connected(load.b, VCC)
        b_gnd = self.uf.connected(load.b, GND)
        return (a_vcc and b_gnd) or (b_vcc and a_gnd)


def solve(circuit, max_iter=200):
    """Fixed-point relay solver.

    The returned history contains the initial all-released state and then one
    state for every update that actually changed something.
    """
    order = [relay.name for relay in circuit.relays]
    states = {name: False for name in order}
    history = [dict(states)]
    seen = {tuple(states[name] for name in order): 0}
    uf = UnionFind(_all_nodes(circuit))

    for iteration in range(1, max_iter + 1):
        uf = UnionFind(_all_nodes(circuit))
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
# Gate library
#
# Coils are always driven by the gate inputs (input node -> GND).  Contacts
# then pull the output either to VCC or to GND.  NO contacts close when the
# relay is energized, NC contacts close when it is released.
# ---------------------------------------------------------------------------


def gate_not(circuit, a, out, prefix):
    """NOT: K coil A-GND; NC OUT-VCC; NO OUT-GND."""
    k = circuit.add_relay(f"{prefix}.K", a, GND)
    k.contact("NC", out, VCC)
    k.contact("NO", out, GND)
    circuit.use(a, out)


def gate_and(circuit, a, b, out, prefix):
    """AND: K1 coil A-GND, K2 coil B-GND.

    VCC --K1 NO-- mid --K2 NO-- OUT   (series pull-up)
    OUT --K1 NC-- GND, OUT --K2 NC-- GND  (parallel pull-down)
    """
    k1 = circuit.add_relay(f"{prefix}.K1", a, GND)
    k2 = circuit.add_relay(f"{prefix}.K2", b, GND)
    mid = circuit.new_node(f"{prefix}.and")
    k1.contact("NO", VCC, mid)
    k2.contact("NO", mid, out)
    k1.contact("NC", out, GND)
    k2.contact("NC", out, GND)
    circuit.use(a, b, out)


def gate_or(circuit, a, b, out, prefix):
    """OR: K1 coil A-GND, K2 coil B-GND.

    VCC --K1 NO-- OUT, VCC --K2 NO-- OUT  (parallel pull-up)
    OUT --K1 NC-- mid --K2 NC-- GND       (series pull-down)
    """
    k1 = circuit.add_relay(f"{prefix}.K1", a, GND)
    k2 = circuit.add_relay(f"{prefix}.K2", b, GND)
    mid = circuit.new_node(f"{prefix}.or")
    k1.contact("NO", VCC, out)
    k2.contact("NO", VCC, out)
    k1.contact("NC", out, mid)
    k2.contact("NC", mid, GND)
    circuit.use(a, b, out)


def gate_xor(circuit, a, b, out, prefix):
    """XOR: K1 coil A-GND, K2 coil B-GND.

    Pull-up:   (K1 NO & K2 NC) or (K1 NC & K2 NO) from VCC to OUT
    Pull-down: (K1 NO & K2 NO) or (K1 NC & K2 NC) from OUT to GND
    The two series branches of each side use their own internal node.
    """
    k1 = circuit.add_relay(f"{prefix}.K1", a, GND)
    k2 = circuit.add_relay(f"{prefix}.K2", b, GND)
    up1 = circuit.new_node(f"{prefix}.up1")
    up2 = circuit.new_node(f"{prefix}.up2")
    dn1 = circuit.new_node(f"{prefix}.dn1")
    dn2 = circuit.new_node(f"{prefix}.dn2")

    k1.contact("NO", VCC, up1)
    k2.contact("NC", up1, out)
    k1.contact("NC", VCC, up2)
    k2.contact("NO", up2, out)

    k1.contact("NO", out, dn1)
    k2.contact("NO", dn1, GND)
    k1.contact("NC", out, dn2)
    k2.contact("NC", dn2, GND)
    circuit.use(a, b, out)


# ---------------------------------------------------------------------------
# 4-bit ripple-carry adder
# ---------------------------------------------------------------------------


def full_adder(circuit, a, b, cin, s, cout, prefix):
    """One full adder: S = A xor B xor Cin, Cout = AB + Cin(A xor B)."""
    x = circuit.new_node(f"{prefix}.x")
    gate_xor(circuit, a, b, x, f"{prefix}.x1")
    gate_xor(circuit, x, cin, s, f"{prefix}.x2")

    ab = circuit.new_node(f"{prefix}.ab")
    gate_and(circuit, a, b, ab, f"{prefix}.and1")

    xc = circuit.new_node(f"{prefix}.xc")
    gate_and(circuit, x, cin, xc, f"{prefix}.and2")

    gate_or(circuit, ab, xc, cout, f"{prefix}.or")


def build_adder():
    circuit = Circuit()
    a_nodes = [f"A{i}" for i in range(4)]
    b_nodes = [f"B{i}" for i in range(4)]
    s_nodes = [f"S{i}" for i in range(4)]
    cin, cout = "Cin", "Cout"
    circuit.use(*a_nodes, *b_nodes, *s_nodes, cin, cout)

    carry = cin
    for i in range(4):
        next_carry = cout if i == 3 else circuit.new_node(f"carry{i + 1}")
        full_adder(
            circuit,
            a_nodes[i],
            b_nodes[i],
            carry,
            s_nodes[i],
            next_carry,
            f"b{i}",
        )
        carry = next_carry

    return circuit, a_nodes, b_nodes, s_nodes, cin, cout


def drive_adder(circuit, a, b, cin, a_nodes, b_nodes, cin_node):
    for i, node in enumerate(a_nodes):
        circuit.drive(node, (a >> i) & 1)
    for i, node in enumerate(b_nodes):
        circuit.drive(node, (b >> i) & 1)
    circuit.drive(cin_node, cin)


def _bit(result, node):
    level = result.level(node)
    if level not in (0, 1):
        raise AssertionError(f"node {node} has no valid logic level: {level!r}")
    return level


# ---------------------------------------------------------------------------
# Tests and demo
# ---------------------------------------------------------------------------


def _check_gate(name, builder, arity, expected, relay_count):
    circuit = Circuit()
    inputs = [f"IN{i}" for i in range(arity)]
    out = "OUT"
    circuit.use(*inputs, out)
    builder(circuit, *inputs, out, "g")

    if len(circuit.relays) != relay_count:
        raise AssertionError(
            f"{name}: expected {relay_count} relays, got {len(circuit.relays)}"
        )

    for bits in itertools.product((0, 1), repeat=arity):
        for node, bit in zip(inputs, bits):
            circuit.drive(node, bit)
        result = solve(circuit)
        if not result.converged:
            raise AssertionError(f"{name}{bits}: solver did not converge")
        got = result.level(out)
        want = expected(*bits)
        if got != want:
            raise AssertionError(f"{name}{bits}: got {got!r}, expected {want}")


def run_tests():
    _check_gate("NOT", gate_not, 1, lambda a: 1 - a, 1)
    _check_gate("AND", gate_and, 2, lambda a, b: a & b, 2)
    _check_gate("OR", gate_or, 2, lambda a, b: a | b, 2)
    _check_gate("XOR", gate_xor, 2, lambda a, b: a ^ b, 2)
    print("GATES OK")

    circuit, a_nodes, b_nodes, s_nodes, cin, cout = build_adder()
    checked = 0
    for a in range(16):
        for b in range(16):
            for carry_in in (0, 1):
                drive_adder(circuit, a, b, carry_in, a_nodes, b_nodes, cin)
                result = solve(circuit)
                if not result.converged:
                    raise AssertionError(f"adder {a}+{b}+{carry_in}: no convergence")

                got = sum(_bit(result, node) << i for i, node in enumerate(s_nodes))
                got_cout = _bit(result, cout)
                total = a + b + carry_in
                want = total & 0xF
                want_cout = (total >> 4) & 1
                if (got, got_cout) != (want, want_cout):
                    raise AssertionError(
                        f"adder {a}+{b}+{carry_in}: got {got}/{got_cout}, "
                        f"expected {want}/{want_cout}"
                    )
                checked += 1

    if checked != 512:
        raise AssertionError(f"expected 512 combinations, checked {checked}")
    print("ADDER OK 512/512")
    print(f"TOTAL RELAYS {len(circuit.relays)}")


def _frame_text(step, states, circuit):
    entries = [
        f"{relay.name}{'[O]' if states[relay.name] else '[ ]'}"
        for relay in circuit.relays
    ]
    lines = [f"--- step {step} ---"]
    for i in range(0, len(entries), 4):
        lines.append("  " + " ".join(entries[i : i + 4]))
    return "\n".join(lines)


def run_demo():
    circuit, a_nodes, b_nodes, s_nodes, cin, cout = build_adder()
    drive_adder(circuit, 7, 5, 0, a_nodes, b_nodes, cin)
    result = solve(circuit)
    if not result.converged:
        print("OSCILLATION" if result.oscillated else "NO CONVERGENCE")
        return 1

    # Skip the initial all-released state: it is not a propagation step.
    frames = list(enumerate(result.history[1:], start=1))
    if not frames:
        frames = [(0, result.states)]
    if len(frames) > 40:
        print(f"(showing 20 first and 20 last of {len(frames)} frames)")
        frames = frames[:20] + frames[-20:]
    for step, states in frames:
        print(_frame_text(step, states, circuit))

    total = sum(_bit(result, node) << i for i, node in enumerate(s_nodes))
    total += _bit(result, cout) << 4
    print(f"7 + 5 = {total}")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--test", action="store_true", help="run exhaustive tests")
    group.add_argument("--demo", action="store_true", help="animate 7 + 5")
    args = parser.parse_args(argv)

    if args.test:
        run_tests()
        return 0
    return run_demo()


if __name__ == "__main__":
    raise SystemExit(main())
