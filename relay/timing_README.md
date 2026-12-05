# Relay timing and hazard search

`timing.py` adds **time** to the contact-level relay model in `relay.py` and uses
it to hunt for hazards (glitches) in the verified 4-bit ripple-carry adder.
It reuses `relay.py` unchanged: the same `UnionFind`, the same energisation rule,
the same `build_adder` / `drive_adder`, and `solve` for the settled states.

Run from the repository root:

```
python relay/timing.py
```

Exit code 0 and a printed `TIMING OK` mean every one of the 4608 transitions
settled to the arithmetically correct value.

## Delayed relay model

Each relay has two integer delays, in ticks:

* **pull-in**  (`DEFAULT_PULL_IN = 3`)  -- released -> energised
* **drop-out** (`DEFAULT_DROP_OUT = 2`) -- energised -> released

They are stored per relay in a `{name: (pull_in, drop_out)}` dict, so any relay
can be given its own values by calling `search(delays=...)`.

The simulation is discrete and synchronous. For each tick:

1. Build a union-find over the **current** contact states (drivers tied to
   VCC/GND, NO closed when energised, NC closed when released) -- exactly the
   rule used by `relay.solve`.
2. For every relay, compute whether its coil is energised.
3. If the target differs from the relay's state, arm a timer with the matching
   delay. If the target changes back before the timer expires, **cancel** it
   (inertial delay). A timer that reaches zero switches the relay.
4. All expiring relays switch together at the tick boundary, then the next
   tick re-evaluates.

Inputs are driven instantly at tick 0 of a transition. A transition starts from
the settled old state (a fixed point of `relay.solve`) and runs until the
network is stable again: no pending timers and every coil target equals its
relay state.

## Hazard search

For all 512 input states `(A, B, Cin)` and each of the 9 single-bit flips
(`A0..A3`, `B0..B3`, `Cin`) the script runs the delayed simulation
(4608 transitions). For each transition it records:

* the settling time (index of the first stable tick),
* the per-tick values of `S0..S3` and `Cout`,
* and asserts the settled value equals the ideal arithmetic result and the
  value found by `relay.solve`.

An output's value sequence is compressed into **runs** (consecutive duplicates
removed). A clean transition is `[old]` when `old == final`, or `[old, final]`
when they differ. Anything else is a **glitch**: a wrong intermediate value, a
floating (`-`) or short (`X`) node, or a re-toggle that leaves and returns to
the final value. This is stricter and more meaningful than "differs from the
final value", which would also flag the normal old value while a change is
propagating.

## Results

With the default delays (pull-in 3, drop-out 2):

```
TIMING OK
TRANSITIONS 4608
GLITCHES 512 (11.11%)
MAX SETTLE 27 ticks
```

* 512 of 4608 single-bit transitions show at least one output glitch (11.11%).
* The longest settling time is 27 ticks.
* Every settled value matched arithmetic (512 input states, all transitions).

Worst (longest glitching) example, `A=1 B=15 Cin=1 -> A=0 B=15 Cin=1`
(flip `A0`):

```
old   S0=1 S1=0 S2=0 S3=0 Cout=1     (1 + 15 + 1 = 17 -> S=1, Cout=1)
final S0=0 S1=0 S2=0 S3=0 Cout=1     (0 + 15 + 1 = 16 -> S=0, Cout=1)
```

During the transient `S1`, `S2`, `S3` each pulse to 1 and back to 0, and `Cout`
dips to 0 before returning to 1 -- e.g. `S1` is 1 from tick 6 to tick 10, `S2` is
1 from tick 10 to tick 13, `S3` is 1 from tick 14 to tick 22, and `Cout` is 0
from tick 16 to tick 25. Each is a carry/ripple hazard: an output visits a value
that is neither its old nor its final value before settling.

Settling-time histogram (ticks -> transitions):

```
  2: 128    3: 128    4: 512    5: 128    6: 1024   7: 512    8: 384
  9: 384   10: 160   11: 192   12: 352   14: 128   15: 160   16: 48
 17: 64    18: 112   20: 32    21: 64    23: 16    24: 48    26: 16
 27: 16
```

The counts sum to 4608.

## Simplifications

* Uniform inertial delays: a relay's pull-in/drop-out is a fixed number of
  ticks and independent of the coil current; re-targeting cancels a pending
  timer rather than shortening it.
* Synchronous discrete time with all relays committing at the tick boundary;
  there is no analog level, bounce or chattering.
* Coils are ideal (no loading) and contacts are ideal switches, matching the
  static model of `relay.py`.
* A transition is assumed to end at a fixed point; if one did not settle within
  `MAX_TICKS` (500) the script raises instead of reporting. All 4608 settle.

The whole search takes about 10 seconds and is fully deterministic.
