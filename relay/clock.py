#!/usr/bin/env python3
"""Relay clock: a buzzer oscillator, a 4-bit relay counter and a lamp panel.

Only the Python standard library is used.  Run from the repository root:

    python relay/clock.py

Part 1 is a relay buzzer, modelled in discrete time with pull-in and drop-out
delays.  It deliberately never settles, so the fixed-point solver in relay.py
would only ever report an oscillation; a tick-by-tick model is the honest way
to describe a clock.

Part 2 is a 4-bit ripple counter made of T flip-flops.  Each T flip-flop is a
master-slave pair of the D latches from machine.py (each D latch is an SR
latch plus two input-gating relays), so the storage really is the relay SR
latch fixed point.  The chain has no reset line: the solver's power-on seed is
not a valid count state, so the counter is first synchronised to 0 and then
verified over a full cycle.
"""

from __future__ import annotations

from machine import d_latch, solve_from
from relay import GND, VCC, Circuit

# Relay timing used by the buzzer (in ticks).
PULL_IN = 3
DROP_OUT = 2

LAMP_WIDTH = 4


# ---------------------------------------------------------------------------
# Part 1: relay buzzer oscillator (discrete-time stepping model)
# ---------------------------------------------------------------------------


class Buzzer:
    """Relay K whose coil path goes through its own NC contact.

        VCC -- START -- K.NC -- K.coil -- GND

    The START contact is held closed while the buzzer runs; opening it
    removes the supply and the relay drops out for good.

    This is a discrete-time model, not relay.solve().  On every tick the coil
    is checked against the *current* contact state, and the relay itself only
    moves after ``pull_in`` consecutive energised ticks or ``drop_out``
    consecutive de-energised ticks.  That delay is what makes the circuit
    oscillate instead of settling.
    """

    def __init__(self, pull_in=PULL_IN, drop_out=DROP_OUT):
        self.pull_in = pull_in
        self.drop_out = drop_out
        self.pulled = False
        self.up = 0
        self.down = 0

    def tick(self, start=True):
        """Advance one tick; return (K before, K.NC, coil, K after)."""
        before = self.pulled
        contact = not self.pulled  # NC contact is closed while released
        coil = start and contact

        if coil:
            self.up += 1
            self.down = 0
            if self.up >= self.pull_in:
                self.pulled = True
        else:
            self.down += 1
            self.up = 0
            if self.down >= self.drop_out:
                self.pulled = False

        return before, contact, coil, self.pulled


def _on_off(state):
    return "ON" if state else "off"


def _closed_open(state):
    return "closed" if state else "open"


def measure_period(pull_in=PULL_IN, drop_out=DROP_OUT, ticks=60):
    """Return the pull-in period measured over several cycles."""
    buzzer = Buzzer(pull_in, drop_out)
    pull_ticks = []
    was = buzzer.pulled
    for tick in range(ticks):
        _, _, _, now = buzzer.tick()
        if now and not was:
            pull_ticks.append(tick + 1)  # transition happened at end of tick
        was = now
    diffs = [b - a for a, b in zip(pull_ticks, pull_ticks[1:])]
    if not diffs or len(set(diffs)) != 1:
        raise AssertionError(f"inconsistent buzzer period: {diffs}")
    return diffs[0], pull_ticks


def run_oscillator():
    print("=" * 72)
    print("1) Relay buzzer:  VCC -- START -- K.NC -- K.coil -- GND")
    print(f"   discrete-time model: pull_in={PULL_IN} ticks, drop_out={DROP_OUT} ticks")
    print()
    print("  tick   K     K.NC    coil   next K   event")
    print("  " + "-" * 54)

    buzzer = Buzzer()
    rows = [buzzer.tick() for _ in range(12)]
    for tick, (before, contact, coil, after) in enumerate(rows):
        event = ""
        if after and not before:
            event = "<- pulls in"
        elif before and not after:
            event = "<- drops out"
        print(
            f"  {tick:4d}   {_on_off(before):<5} {_closed_open(contact):<7}"
            f" {_on_off(coil):<6} {_on_off(after):<6} {event}"
        )

    period, pull_ticks = measure_period()
    if period != PULL_IN + DROP_OUT:
        raise AssertionError(
            f"period {period} != pull_in + drop_out {PULL_IN + DROP_OUT}"
        )

    # A second timing pair, to show the period really is the sum of the delays.
    other_period, _ = measure_period(2, 4)
    if other_period != 6:
        raise AssertionError(f"second buzzer period {other_period} != 6")

    # Releasing START stops the buzzer.
    buzzer = Buzzer()
    for _ in range(PULL_IN):
        buzzer.tick()
    if not buzzer.pulled:
        raise AssertionError("buzzer did not pull in")
    for _ in range(DROP_OUT):
        _, _, coil, pulled = buzzer.tick(start=False)
        if coil:
            raise AssertionError("coil energised with START released")
    if pulled:
        raise AssertionError("buzzer did not drop out when START released")

    print()
    print(
        f"  two full periods shown (ticks 0..9); period = {period} ticks"
        f" = pull-in {PULL_IN} + drop-out {DROP_OUT}"
    )
    print(f"  pull-in ticks: {pull_ticks[:4]}")
    print(f"  second timing pair (2, 4) -> period {other_period} ticks")
    print("  START released -> K drops out and stays released")
    print(f"CLOCK OK  period = {period} ticks")
    print()
    return period


# ---------------------------------------------------------------------------
# Part 2: 4-bit relay counter from T flip-flops
# ---------------------------------------------------------------------------


def _invert(circuit, a, out, prefix):
    """NOT gate: K coil A-GND; NC OUT-VCC; NO OUT-GND."""
    k = circuit.add_relay(f"{prefix}.K", a, GND)
    k.contact("NC", out, VCC)
    k.contact("NO", out, GND)


def t_flip_flop(circuit, clk, q, prefix):
    """Rising-edge toggle flip-flop made of two SR latches.

    master D latch:  D = ~Q,  EN = ~CLK
    slave  D latch:  D = master.Q,  EN = CLK

    While CLK is low the master follows ~Q and the slave holds; on a rising
    edge the slave copies the master, so Q toggles exactly once per edge.
    Splitting the two halves over the two clock levels is what keeps the
    fixed-point solver from racing: at any level only one half is enabled.

    Returns the ~Q node so the next stage can be clocked on Q's falling edge.
    """
    nclk = f"{prefix}.nclk"
    nq = f"{prefix}.nq"
    qm = f"{prefix}.qm"
    _invert(circuit, clk, nclk, f"{prefix}.invclk")
    _invert(circuit, q, nq, f"{prefix}.invq")
    d_latch(circuit, nq, nclk, qm, f"{prefix}.master")
    d_latch(circuit, qm, clk, q, f"{prefix}.slave")
    return nq


def build_counter():
    """Four T flip-flops in a ripple chain (Q0 is the least significant bit)."""
    circuit = Circuit()
    clk = "CLK"
    q_nodes = [f"Q{i}" for i in range(4)]
    circuit.use(clk, *q_nodes)

    clock = clk
    for i, q in enumerate(q_nodes):
        # Stage i+1 is clocked by ~Q_i: a rising edge there is a falling
        # edge of Q_i, which is exactly when the next bit must toggle.
        clock = t_flip_flop(circuit, clock, q, f"t{i}")
    return circuit, clk, q_nodes


def _bit(result, node):
    level = result.level(node)
    if level not in (0, 1):
        raise AssertionError(f"node {node} has no logic level: {level!r}")
    return level


def _word(result, nodes):
    return sum(_bit(result, node) << i for i, node in enumerate(nodes))


class RelayCounter:
    """Clock-phase driver around the relay counter circuit."""

    def __init__(self):
        self.circuit, self.clk, self.q_nodes = build_counter()
        self.circuit.drive(self.clk, 0)
        self.state = None
        self.value = self._settle()

    def _settle(self):
        result = solve_from(self.circuit, self.state)
        if not result.converged:
            raise AssertionError("relay counter did not settle")
        self.state = result.states
        return _word(result, self.q_nodes)

    def pulse(self):
        """One clock pulse: high, settle, low, settle."""
        self.circuit.drive(self.clk, 1)
        self._settle()
        self.circuit.drive(self.clk, 0)
        self.value = self._settle()
        return self.value

    def sync_to_zero(self):
        """The chain has no reset line; walk it to 0 (at most 16 pulses)."""
        for _ in range(16):
            if self.value == 0:
                return
            self.pulse()
        raise AssertionError("counter never reached 0")


def lamps(value):
    """ASCII lamp panel, Q0 on the left (matches the task's 5 example)."""
    return "".join("[O]" if (value >> i) & 1 else "[ ]" for i in range(LAMP_WIDTH))


def run_counter():
    print("=" * 72)
    print("2) 4-bit relay counter: four T flip-flops (master-slave SR latches)")
    counter = RelayCounter()
    counter.sync_to_zero()
    print("   synchronised to 0 (power-on phase is arbitrary, no reset line)")

    sequence = [counter.value]
    print(f"   start     {lamps(counter.value)}  = {counter.value}")
    for _ in range(16):
        value = counter.pulse()
        sequence.append(value)
        print(f"   pulse {len(sequence) - 1:2d}  {lamps(value)}  = {value}")

    expected = list(range(16)) + [0]
    if sequence != expected:
        raise AssertionError(f"counter sequence {sequence} != {expected}")

    print()
    print(f"   sequence: {', '.join(str(v) for v in sequence)}")
    print(f"   {len(sequence)} states (0 + 16 pulses) = 0..15..0")
    print(f"   counter relays: {len(counter.circuit.relays)}")
    print(
        f"   total relays: {1 + len(counter.circuit.relays)}"
        f" (buzzer 1 + start switch + counter {len(counter.circuit.relays)})"
    )
    print("COUNTER OK 0..15..0")
    return sequence


# ---------------------------------------------------------------------------
# Part 3: lamp panel table
# ---------------------------------------------------------------------------


def run_panel(sequence):
    print("=" * 72)
    print("3) Lamp panel (Q0 left .. Q3 right)")
    print()
    print("   value   lamps Q0..Q3   Q3..Q0")
    print("   " + "-" * 34)
    for value in range(16):
        print(f"   {value:5d}   {lamps(value)}       {value:04b}")

    # The panel must round-trip, and one full cycle must show every value once.
    for value in range(16):
        text = lamps(value)
        decoded = sum(1 << i for i in range(4) if text[i * 3 : i * 3 + 3] == "[O]")
        if decoded != value:
            raise AssertionError(f"panel {text} decodes to {decoded}, not {value}")
    if sorted(sequence[:16]) != list(range(16)):
        raise AssertionError("one cycle does not cover 0..15 exactly once")
    print()
    print("PANEL OK")


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------


def main():
    run_oscillator()
    sequence = run_counter()
    run_panel(sequence)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
