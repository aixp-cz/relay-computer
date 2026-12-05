# Relay clock: buzzer, 4-bit counter, lamp panel

A relay clock built on the contact-level simulator in `relay.py` and the relay
memory in `machine.py`. Standard library only. Run from the repository root:

```bash
python relay/clock.py
```

`relay.py` and `machine.py` are unchanged; everything here lives in
`clock.py`.

## Part 1 - relay buzzer oscillator

```
VCC -- START -- K.NC -- K.coil -- GND
```

`K` is a single relay whose coil path runs through its own normally-closed
contact (and a START contact held closed while the buzzer runs). While `K` is
released the NC contact feeds the coil; once `K` pulls in the contact opens,
the coil loses power, `K` drops out, the contact closes again - and the cycle
repeats. This circuit never settles, so the fixed-point solver in `relay.py`
is the wrong tool: it would only report an oscillation. `clock.py` therefore
uses a discrete-time stepping model instead.

Model: on each tick the coil is checked against the *current* contact state,
and the relay only moves after

- `pull_in` consecutive energised ticks (then it pulls in), or
- `drop_out` consecutive de-energised ticks (then it drops out).

With `pull_in = 3` and `drop_out = 2`:

| tick | K | K.NC | coil | next K | |
|---:|---|---|---|---|---|
| 0 | off | closed | ON | off | |
| 1 | off | closed | ON | off | |
| 2 | off | closed | ON | ON | pulls in |
| 3 | ON | open | off | ON | |
| 4 | ON | open | off | off | drops out |
| 5 | off | closed | ON | off | |
| 6 | off | closed | ON | off | |
| 7 | off | closed | ON | ON | pulls in |
| 8 | ON | open | off | ON | |
| 9 | ON | open | off | off | drops out |

Two full periods are ticks 0..9. The relay is released for `pull_in = 3`
ticks (coil energised) and pulled for `drop_out = 2` ticks (coil
de-energised), so

```
period = pull_in + drop_out = 3 + 2 = 5 ticks
```

Measured from the pull-in transitions at ticks 3, 8, 13, 18: every gap is 5.
A second timing pair `(2, 4)` gives period 6, and releasing START drops the
relay out and keeps it out. `CLOCK OK` is printed when all of this holds.

## Part 2 - 4-bit relay counter

Four T flip-flops in a ripple chain, `Q0` least significant. Each T flip-flop
is a **master-slave pair of D latches** from `machine.py`, and each D latch is
an SR latch (`sr_latch`) plus two input-gating relays:

```
master D latch:  D = ~Q,       EN = ~CLK
slave  D latch:  D = master.Q, EN = CLK
```

While `CLK` is low the master follows `~Q` and the slave holds; on a rising
edge the slave copies the master, so `Q` toggles exactly once per edge.
Splitting the two halves across the two clock levels is what keeps the
fixed-point solver from racing: at any level only one half is enabled. A naive
T flip-flop that drives an SR latch directly with `S = CLK & ~Q`,
`R = CLK & Q` would oscillate inside a single solve (set, then reset, then set
again), which is exactly the fragility the task anticipated.

Stage `i+1` is clocked by `~Q_i` (the inverter is already inside the T
flip-flop): a rising edge there is a falling edge of `Q_i`, which is when the
next bit must toggle.

One clock pulse is two phases, each solved to a fixed point with
`machine.solve_from()` seeded by the previous relay state:

```
CLK = 1, settle, CLK = 0, settle
```

The chain has no reset line, so the solver's power-on seed is not a valid
count state. `clock.py` first walks the counter to `0` (at most 16 pulses) and
then verifies one full cycle. The printed sequence is

```
0, 1, 2, ..., 15, 0
```

17 states (the initial 0 plus 16 pulses), ending with `COUNTER OK 0..15..0`.

Relay count per T flip-flop: 2 inverters + 2 D latches x 5 relays = **12**.
Four stages = **48** relays.

## Part 3 - ASCII lamp panel

`[O]` is a lit lamp, `[ ]` a dark one, `Q0` on the left (the order of the
task's `[O][ ][O][ ] = 5` example). A line is printed after every pulse:

```
[O][ ][O][ ]  = 5
```

and a 16-row table lists every value with its lamps and its normal `Q3..Q0`
binary. The panel is checked by decoding each lamp string back to its value
and by confirming that one cycle covers `0..15` exactly once (`PANEL OK`).

## Relay counts

| block | relays |
|---|---:|
| buzzer `K` (+ START switch) | 1 |
| counter, 4 T flip-flops | 48 |
| total | **49** |

## Results

```
$ python relay/clock.py
...
CLOCK OK  period = 5 ticks

...
sequence: 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 0
COUNTER OK 0..15..0

...
PANEL OK
```

Exit code 0. `CLOCK OK`, `COUNTER OK` and `PANEL OK` are assertions, not just
labels: each is printed only after the corresponding check passes.

## Simplifications

- The START contact is a switch, not a relay, and the buzzer's contact is not
  wired to the counter's `CLK` node. The oscillator is a tick model while the
  counter is a fixed-point model; keeping them separate avoids mixing two
  time bases. Driving `CLK` from the buzzer contact would be the next step.
- The T flip-flop is built from `machine.d_latch`, which wraps `sr_latch`,
  rather than from `sr_latch` and hand-wired gating contacts directly. The
  storage element is still the relay SR latch fixed point.
- The counter has no reset line; synchronisation to 0 stands in for one.
- The lamp order is `Q0..Q3` left to right, matching the task's example.
  Conventional binary is shown in a separate `Q3..Q0` column.
