#!/usr/bin/env python3
"""Clocked 4-bit relay counter: buzzer clock + relay edge detector + reset.

Builds on clock.py (buzzer oscillator, T flip-flop counter) and machine.py
(seeded fixed-point solver, D latches).  Only the standard library is used.

    python relay/clocked_counter.py --test
    python relay/clocked_counter.py --run

What is new here
----------------
* The counter now advances once per buzzer *period* instead of on every
  tick.  A relay edge detector turns the rising edge of the buzzer relay K
  into a one-tick PULSE that is the counter clock.
* Every latch cell has a RESET contact, so the counter can be forced to 0
  from any value.

Two models are combined
-----------------------
The buzzer (clock.Buzzer) and the edge relay are discrete-time devices with
pull-in / drop-out delays; the counter is a contact network solved to a
fixed point.  The two edge-detector relays are therefore *frozen* in the
fixed-point solve: their contact states come from the stepping model, and
everything else (the counter latches) is solved electrically.  This keeps
the edge detector genuinely contact-based (a NO contact in series with a
delayed NC contact) without asking the instantaneous solver to invent a
delay it does not have.
"""

from __future__ import annotations

import argparse

from clock import Buzzer, DROP_OUT, PULL_IN, _invert, lamps, measure_period
from machine import _bit, _word
from relay import GND, VCC, Circuit, SolveResult, UnionFind


# ---------------------------------------------------------------------------
# Seeded solver with frozen (stepping-model) relays
# ---------------------------------------------------------------------------


def solve_frozen(circuit, seed=None, frozen=None, max_iter=200):
    """machine.solve_from(), except relays in ``frozen`` keep their state.

    The frozen relays are the ones whose timing lives in the discrete-time
    model (the buzzer relay and the delayed edge relay).  Their contacts are
    still unioned like any other contact; only their state update is skipped.
    """
    frozen = frozen or {}
    order = [relay.name for relay in circuit.relays]
    states = {name: False for name in order}
    if seed:
        for name, value in seed.items():
            if name in states:
                states[name] = bool(value)
    for name, value in frozen.items():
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
            if relay.name in frozen:
                new_states[relay.name] = bool(frozen[relay.name])
                continue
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
# Delayed relay (same timing rule as the buzzer)
# ---------------------------------------------------------------------------


class DelayedRelay:
    """Relay with pull-in / drop-out delays, driven by an external coil."""

    def __init__(self, pull_in, drop_out):
        self.pull_in = pull_in
        self.drop_out = drop_out
        self.pulled = False
        self.up = 0
        self.down = 0

    def tick(self, coil):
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
        return self.pulled


# ---------------------------------------------------------------------------
# Contact-level memory with a shared reset line
# ---------------------------------------------------------------------------


def sr_latch_reset(circuit, s, r, q, prefix, rst):
    """machine.sr_latch() with a RESET contact in series with the coil.

        VCC - S.NO - P           VCC - K.NO - P        (set / hold)
        P - R.NC - X - RST.NC - XR - K.coil - GND      (reset or global reset)

    With RST energised the memory relay loses its supply no matter what the
    set or hold path does, so the stored bit drops to 0 (Q is read through
    K.NO / K.NC).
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
    """machine.d_latch() built on sr_latch_reset()."""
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


def t_flip_flop_reset(circuit, clk, q, prefix, rst):
    """clock.t_flip_flop() with reset-capable latches.

    Rising-edge toggle: master D latch (D=~Q, EN=~CLK) and slave D latch
    (D=master.Q, EN=CLK).  Returns the ~Q node for the ripple chain.
    """
    nclk = f"{prefix}.nclk"
    nq = f"{prefix}.nq"
    qm = f"{prefix}.qm"
    _invert(circuit, clk, nclk, f"{prefix}.invclk")
    _invert(circuit, q, nq, f"{prefix}.invq")
    d_latch_reset(circuit, nq, nclk, qm, f"{prefix}.master", rst)
    d_latch_reset(circuit, qm, clk, q, f"{prefix}.slave", rst)
    return nq


# ---------------------------------------------------------------------------
# The clocked counter
# ---------------------------------------------------------------------------

EDGE_PULL_IN = 1
EDGE_DROP_OUT = 1


class ClockedCounter:
    """Buzzer clock -> relay rising-edge detector -> 4-bit counter with reset.

    Per tick the buzzer relay K and the delayed edge relay E have the states
    they had at the start of the tick; PULSE is the series contact

        VCC - K.NO - mid - E.NC - PULSE      (pulse = K and not E)

    with pull-downs K.NC and E.NO.  E pulls in one tick after K, so on the
    first tick K is closed E is still released and PULSE is high for exactly
    one tick per buzzer period, on the rising edge of K.
    """

    def __init__(self, pull_in=PULL_IN, drop_out=DROP_OUT):
        self.pull_in = pull_in
        self.drop_out = drop_out
        self.buzzer = Buzzer(pull_in, drop_out)
        self.k = False                      # buzzer relay state
        self.edge = DelayedRelay(EDGE_PULL_IN, EDGE_DROP_OUT)
        self.e = False                      # delayed edge relay state

        self.circuit = Circuit()
        self.k_node = "K"
        self.circuit.use(self.k_node, "RESET", "PULSE")
        self.buzz_relay = self.circuit.add_relay("buzz.K", self.k_node, GND)
        self.edge_relay = self.circuit.add_relay("edge.E", self.k_node, GND)
        self.rst_relay = self.circuit.add_relay("reset.RST", "RESET", GND)

        mid = "edge.mid"
        self.circuit.use(mid)
        self.buzz_relay.contact("NO", VCC, mid)
        self.edge_relay.contact("NC", mid, "PULSE")
        self.edge_relay.contact("NO", "PULSE", GND)
        self.buzz_relay.contact("NC", "PULSE", GND)

        self.clk = "PULSE"
        self.q_nodes = [f"Q{i}" for i in range(4)]
        self.circuit.use(*self.q_nodes)
        clock_node = self.clk
        for i, q in enumerate(self.q_nodes):
            clock_node = t_flip_flop_reset(
                self.circuit, clock_node, q, f"t{i}", self.rst_relay
            )

        self.circuit.drive(self.k_node, 0)
        self.circuit.drive("RESET", 0)
        self.state = None
        self.tick_index = 0
        self.value = 0
        self._settle({"buzz.K": False, "edge.E": False})
        # The power-on fixed point is arbitrary; the reset line pins it to 0.
        self.reset()

    def _settle(self, frozen):
        result = solve_frozen(self.circuit, seed=self.state, frozen=frozen)
        if not result.converged:
            raise AssertionError("clocked counter did not settle")
        self.state = result.states
        self.value = _word(result, self.q_nodes)
        return result

    def tick(self):
        """One tick.  Returns (tick, K during tick, value, event)."""
        k_before = self.k
        e_before = self.e
        frozen = {"buzz.K": k_before, "edge.E": e_before}
        self.circuit.drive(self.k_node, 1 if k_before else 0)
        result = self._settle(frozen)

        pulse = _bit(result, "PULSE")
        expected = 1 if (k_before and not e_before) else 0
        if pulse != expected:
            raise AssertionError(f"edge detector: PULSE={pulse}, expected {expected}")

        # Advance the discrete-time devices using the level seen this tick.
        _, _, _, k_after = self.buzzer.tick()
        self.k = k_after
        self.e = self.edge.tick(1 if k_before else 0)

        row = (self.tick_index, k_before, self.value, "edge" if pulse else "")
        self.tick_index += 1
        return row

    def reset(self):
        """Assert RESET, settle, release, settle.  Returns the value after."""
        frozen = {"buzz.K": self.k, "edge.E": self.e}
        self.circuit.drive("RESET", 1)
        for _ in range(2):
            self._settle(frozen)
        if self.value != 0:
            raise AssertionError(f"reset left counter at {self.value}")
        self.circuit.drive("RESET", 0)
        for _ in range(2):
            self._settle(frozen)
        return self.value


# ---------------------------------------------------------------------------
# Lamps / table helpers
# ---------------------------------------------------------------------------


def k_text(state):
    return "ON" if state else "off"


# ---------------------------------------------------------------------------
# Tests and demo
# ---------------------------------------------------------------------------


def run_tests():
    period, _ = measure_period()
    if period != PULL_IN + DROP_OUT:
        raise AssertionError(f"buzzer period {period} != {PULL_IN + DROP_OUT}")

    counter = ClockedCounter()
    edges = []
    for _ in range(8 * period + period):
        row = counter.tick()
        if row[3] == "edge":
            edges.append(counter.value)

    expected = list(range(1, 9))
    if edges[:8] != expected:
        raise AssertionError(f"counter sequence {edges[:8]} != {expected}")
    print("CLOCKED COUNTER OK")

    sequence = [0] + edges[:8]
    print(f"period = {period} ticks")
    print(f"counter sequence: {', '.join(str(v) for v in sequence)}")

    before = counter.value
    after = counter.reset()
    if after != 0:
        raise AssertionError(f"reset from {before} gave {after}")

    # Reset must win from every reachable count.
    checked = 0
    for target in range(16):
        guard = 0
        while counter.value != target:
            counter.tick()
            guard += 1
            if guard > 200:
                raise AssertionError(f"counter never reached {target}")
        if counter.reset() != 0:
            raise AssertionError(f"reset from {target} did not give 0")
        checked += 1
    print(f"RESET OK (first from {before}, then all {checked} values)")
    print(f"relay count: {len(counter.circuit.relays)}")
    return 0


def run_table():
    counter = ClockedCounter()
    period, _ = measure_period()
    print(f"buzzer period = {period} ticks; one edge per period")
    print()
    print("  tick   K     counter        event")
    print("  " + "-" * 38)
    for _ in range(2 * period + 2):
        tick, k, value, event = counter.tick()
        print(f"  {tick:4d}   {k_text(k):<5} {lamps(value)}   {event}")
    counter.reset()
    print(f"  {'':4s}   {'':5} {lamps(counter.value)}   reset")
    for _ in range(period + 2):
        tick, k, value, event = counter.tick()
        print(f"  {tick:4d}   {k_text(k):<5} {lamps(value)}   {event}")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--test", action="store_true", help="run the checks")
    group.add_argument("--run", action="store_true", help="print the tick table")
    args = parser.parse_args(argv)

    if args.test:
        return run_tests()
    return run_table()


if __name__ == "__main__":
    raise SystemExit(main())
