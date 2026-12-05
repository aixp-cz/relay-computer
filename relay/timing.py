#!/usr/bin/env python3
"""Delayed relay timing and hazard (glitch) search for the 4-bit adder.

This module builds directly on ``relay.py``: it reuses the same contact-level
circuit model, the same union-find energisation rule and the same
``build_adder`` ripple-carry adder.  The only thing it adds is *time*: every
relay now has a pull-in delay and a drop-out delay expressed in integer ticks,
and the network is simulated in discrete time.

Model
-----
At each tick the coil targets are computed from the *current* contact states
(exactly the union-find rule of ``relay.py``).  A relay whose target differs
from its state starts a timer; if the target changes back before the timer
fires the timer is cancelled.  When the timer expires the relay switches.  All
relays switch synchronously at the tick boundary, so one tick is one round of
"evaluate, then commit".

Inputs are driven instantly at tick 0 of a transition.  A transition starts
from the settled old state (the fixed point found by ``relay.solve``) and runs
until the network is stable again (no pending timers and every coil target
equals its relay state).

Hazards
-------
For an output, the sequence of values from the old settled value to the new
settled value is compressed into runs.  A clean transition has exactly
``[old]`` when old == final, or ``[old, final]`` when they differ.  Anything
else -- a wrong intermediate value, a floating (``-``) node, a short (``X``) or
a re-toggle -- is a glitch (a hazard).

Standard library only.  Run from the repository root::

    python relay/timing.py
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass, field

from relay import (
    GND,
    VCC,
    UnionFind,
    build_adder,
    drive_adder,
    solve,
)

DEFAULT_PULL_IN = 3
DEFAULT_DROP_OUT = 2
MAX_TICKS = 500
OUTPUT_NAMES = ("S0", "S1", "S2", "S3", "Cout")


# ---------------------------------------------------------------------------
# Delayed relay model
# ---------------------------------------------------------------------------


def _build_uf(circuit, states):
    """Union-find over the closed contacts for one relay state snapshot."""
    uf = UnionFind()
    for node, level in circuit.drivers.items():
        uf.union(node, VCC if level else GND)
    for relay in circuit.relays:
        energized = states[relay.name]
        for contact in relay.contacts:
            # NO closes when energised, NC closes when released.
            if (contact.kind == "NO") == energized:
                uf.union(contact.a, contact.b)
    return uf


def _energized(relay, uf):
    a, b = relay.coil_a, relay.coil_b
    a_vcc = uf.connected(a, VCC)
    a_gnd = uf.connected(a, GND)
    b_vcc = uf.connected(b, VCC)
    b_gnd = uf.connected(b, GND)
    return (a_vcc and b_gnd) or (b_vcc and a_gnd)


def _level(uf, node):
    """1, 0, None (floating) or 'SHORT' -- same convention as relay.py."""
    to_vcc = uf.connected(node, VCC)
    to_gnd = uf.connected(node, GND)
    if to_vcc and to_gnd:
        return "SHORT"
    if to_vcc:
        return 1
    if to_gnd:
        return 0
    return None


@dataclass
class Trace:
    settled: bool
    ticks: int  # index of the first stable tick
    states: dict
    outputs: list  # one tuple of output levels per tick, 0..ticks inclusive


def simulate(circuit, delays, start_states, max_ticks=MAX_TICKS):
    """Run the delayed network from ``start_states`` until it settles.

    ``delays`` maps relay name -> (pull_in, drop_out) in ticks.
    """
    order = [relay.name for relay in circuit.relays]
    states = dict(start_states)
    timers = {}  # name -> [target, remaining]
    outputs = []

    for tick in range(max_ticks + 1):
        uf = _build_uf(circuit, states)
        targets = {relay.name: _energized(relay, uf) for relay in circuit.relays}
        outputs.append(tuple(_level(uf, node) for node in OUTPUT_NAMES))

        if not timers and all(targets[name] == states[name] for name in order):
            return Trace(True, tick, states, outputs)

        # (Re)arm or cancel timers from this tick's targets.
        for name in order:
            target = targets[name]
            timer = timers.get(name)
            if timer is not None and timer[0] != target:
                del timers[name]
                timer = None
            if timer is None and target != states[name]:
                pull_in, drop_out = delays[name]
                timers[name] = [target, pull_in if target else drop_out]

        # Advance one tick: decrement, then commit expiring timers.
        for name in list(timers):
            timers[name][1] -= 1
            if timers[name][1] <= 0:
                states[name] = timers[name][0]
                del timers[name]

    return Trace(False, max_ticks, states, outputs)


# ---------------------------------------------------------------------------
# Hazard classification
# ---------------------------------------------------------------------------


def _runs(sequence):
    runs = []
    for value in sequence:
        if not runs or runs[-1] != value:
            runs.append(value)
    return runs


def classify(old, final, sequence):
    """Return (is_glitch, runs) for one output over one transition."""
    runs = _runs(sequence)
    expected = [old] if old == final else [old, final]
    return runs != expected, runs


def _fmt(value):
    if value == 0:
        return "0"
    if value == 1:
        return "1"
    if value is None:
        return "-"
    return "X"


def _out_text(outputs):
    return " ".join(
        f"{name}={_fmt(value)}" for name, value in zip(OUTPUT_NAMES, outputs)
    )


# ---------------------------------------------------------------------------
# Adder hazard search
# ---------------------------------------------------------------------------


def _input_bits():
    return [("A", i) for i in range(4)] + [("B", i) for i in range(4)] + [("Cin", 0)]


def _flip(a, b, cin, group, index):
    if group == "A":
        return a ^ (1 << index), b, cin
    if group == "B":
        return a, b ^ (1 << index), cin
    return a, b, cin ^ 1


def search(delays=None):
    circuit, a_nodes, b_nodes, s_nodes, cin = _adder_parts()
    if delays is None:
        delays = {relay.name: (DEFAULT_PULL_IN, DEFAULT_DROP_OUT) for relay in circuit.relays}

    # Settle every input state once and remember its state and output levels.
    solved = {}
    for a in range(16):
        for b in range(16):
            for c in (0, 1):
                drive_adder(circuit, a, b, c, a_nodes, b_nodes, cin)
                result = solve(circuit)
                if not result.converged:
                    raise AssertionError(f"input {(a, b, c)} did not settle")
                outputs = tuple(_level(result.uf, node) for node in OUTPUT_NAMES)
                solved[(a, b, c)] = (dict(result.states), outputs)

    transitions = 0
    glitch_transitions = 0
    glitch_outputs = 0
    settle_times = []
    worst = None

    for a in range(16):
        for b in range(16):
            for c in (0, 1):
                old_states, old_outputs = solved[(a, b, c)]
                for group, index in _input_bits():
                    na, nb, nc = _flip(a, b, c, group, index)
                    drive_adder(circuit, na, nb, nc, a_nodes, b_nodes, cin)
                    trace = simulate(circuit, delays, old_states)
                    transitions += 1

                    if not trace.settled:
                        raise AssertionError(
                            f"transition {(a, b, c)} flip {group}{index} did not settle "
                            f"within {MAX_TICKS} ticks"
                        )

                    settle_times.append(trace.ticks)
                    final_outputs = trace.outputs[-1]

                    # Arithmetic check on the settled value.
                    total = na + nb + nc
                    expected = tuple((total >> i) & 1 for i in range(4)) + (
                        (total >> 4) & 1,
                    )
                    if final_outputs != expected:
                        raise AssertionError(
                            f"transition {(a, b, c)} flip {group}{index}: "
                            f"settled to {final_outputs}, expected {expected}"
                        )
                    if final_outputs != solved[(na, nb, nc)][1]:
                        raise AssertionError(
                            f"transition {(a, b, c)} flip {group}{index}: delayed "
                            f"value {final_outputs} differs from solve() "
                            f"{solved[(na, nb, nc)][1]}"
                        )
                    if trace.outputs[0] != old_outputs:
                        raise AssertionError(
                            f"transition {(a, b, c)} flip {group}{index}: tick 0 "
                            f"output {trace.outputs[0]} is not the old settled value "
                            f"{old_outputs}"
                        )

                    glitched_here = []
                    for j, name in enumerate(OUTPUT_NAMES):
                        sequence = [row[j] for row in trace.outputs]
                        glitched, runs = classify(old_outputs[j], final_outputs[j], sequence)
                        if glitched:
                            glitched_here.append((name, runs))

                    if glitched_here:
                        glitch_transitions += 1
                        glitch_outputs += len(glitched_here)
                        score = (trace.ticks, len(glitched_here))
                        if worst is None or score > worst[0]:
                            worst = (
                                score,
                                {
                                    "old": (a, b, c),
                                    "group": group,
                                    "index": index,
                                    "new": (na, nb, nc),
                                    "old_outputs": old_outputs,
                                    "final_outputs": final_outputs,
                                    "outputs": trace.outputs,
                                    "glitched": glitched_here,
                                },
                            )

    return {
        "transitions": transitions,
        "glitch_transitions": glitch_transitions,
        "glitch_outputs": glitch_outputs,
        "settle_times": settle_times,
        "worst": worst[1] if worst else None,
    }


def _adder_parts():
    circuit, a_nodes, b_nodes, s_nodes, cin, _cout = build_adder()
    return circuit, a_nodes, b_nodes, s_nodes, cin


# ---------------------------------------------------------------------------
# Reporting
# ---------------------------------------------------------------------------


def _print_worst(worst):
    if worst is None:
        print("WORST GLITCH: none")
        return

    a, b, c = worst["old"]
    na, nb, nc = worst["new"]
    bit = "Cin" if worst["group"] == "Cin" else f"{worst['group']}{worst['index']}"
    print(
        f"WORST GLITCH: A={a} B={b} Cin={c} -> A={na} B={nb} Cin={nc} "
        f"(flip {bit})"
    )
    print(f"  old   {_out_text(worst['old_outputs'])}")
    print(f"  final {_out_text(worst['final_outputs'])}")
    names = ", ".join(name for name, _ in worst["glitched"])
    print(f"  glitched outputs: {names}")

    header = "  tick | " + " ".join(f"{name:>4}" for name in OUTPUT_NAMES)
    print(header)
    print("  " + "-" * (len(header) - 2))
    for tick, row in enumerate(worst["outputs"]):
        cells = " ".join(f"{_fmt(value):>4}" for value in row)
        print(f"  {tick:>4} | {cells}")


def _print_histogram(settle_times):
    counts = Counter(settle_times)
    print("SETTLE HISTOGRAM")
    for ticks in sorted(counts):
        bar = "#" * counts[ticks]
        print(f"  {ticks:>3} ticks | {counts[ticks]:>6} {bar}")


def main():
    result = search()

    transitions = result["transitions"]
    glitches = result["glitch_transitions"]
    settle_times = result["settle_times"]
    percent = 100.0 * glitches / transitions if transitions else 0.0

    print("TIMING OK")
    print(f"TRANSITIONS {transitions}")
    print(f"GLITCHES {glitches} ({percent:.2f}%)")
    print(f"MAX SETTLE {max(settle_times)} ticks")
    print()
    _print_worst(result["worst"])
    print()
    _print_histogram(settle_times)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
