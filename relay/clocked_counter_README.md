# Clocked 4-bit relay counter

`clocked_counter.py` connects the relay buzzer from `clock.py` to the 4-bit
relay counter and adds a reset line. Standard library only.

```sh
python relay/clocked_counter.py --test
python relay/clocked_counter.py --run
```

`--test` checks the counter sequence and the reset line and exits 0.
`--run` prints one row per tick: tick, K, the counter as lamps
`[O][ ][O][ ]` (Q0 left), and the event (`edge` or `reset`).

## What is reused

| Piece | Source |
| --- | --- |
| Buzzer oscillator (relay K, own NC contact, pull-in 3, drop-out 2 ticks) | `clock.Buzzer` |
| Period measurement | `clock.measure_period` |
| T flip-flop topology (master/slave D latch pair) | rebuilt from `machine.d_latch` structure, via `clock._invert` |
| Fixed-point solver | `machine.solve_from` structure, extended with frozen relays |
| Lamps / bit helpers | `clock.lamps`, `machine._bit`, `machine._word` |

The D latch and SR latch are rebuilt in this file (`d_latch_reset`,
`sr_latch_reset`) because the reset contact has to live inside each latch
cell; `machine.py` and `clock.py` are left untouched.

## Edge detection

The counter must advance once per buzzer **period**, not once per tick. The
buzzer relay K is high for 2 ticks and low for 3 (period 5), so the detector
uses the **rising edge of K**.

Two relays do it:

```
VCC -- K.NO -- mid -- E.NC -- PULSE      PULSE = K and not E
PULSE -- K.NC -- GND                     pull-down when K open
PULSE -- E.NO -- GND                     pull-down when E pulled
```

* `buzz.K` is the buzzer relay, frozen to the buzzer's current state.
* `edge.E` is a relay with `pull_in = 1`, `drop_out = 1`, coil driven by K.

On the first tick that K is closed, E has not pulled in yet, so `K.NO` and
`E.NC` are both closed and `PULSE` is high. E pulls in at the end of that
tick, `E.NC` opens, and `PULSE` falls. K is still high on the next tick but
the pulse is over. `PULSE` is therefore exactly one tick wide, once per
period, and it is the counter clock.

## Reset

`reset.RST` (coil `RESET - GND`) has a normally-closed contact in the coil
supply of every SR latch in the counter:

```
P - R.NC - X - RST.NC - XR - K.coil - GND
```

When `RESET` is 1 the memory relay cannot be energised no matter what the
set or hold path does, so all four bits drop to 0. The reset is applied
synchronously: assert `RESET`, settle, release, settle. The power-on state
of the latch network is arbitrary, so the constructor also applies one reset
to pin the counter to 0 at start-up.

## Verified numbers

`--test` output:

```
CLOCKED COUNTER OK
period = 5 ticks
counter sequence: 0, 1, 2, 3, 4, 5, 6, 7, 8
RESET OK (first from 9, then all 16 values)
relay count: 51
```

* Period: 5 ticks = pull-in 3 + drop-out 2 (same as `clock.py`).
* Sequence over 8 periods after start-up reset: 0,1,2,3,4,5,6,7,8.
* Reset checked from all 16 counter values, all give 0.
* Relays: 51 = 1 buzzer K + 1 edge E + 1 reset RST + 48 counter
  (4 T flip-flops x 12 = 2 D latches x (2 input relays + 3 SR relays) + 2
  inverters each).

## Simplifications

* **Edge relays are frozen in the fixed-point solve.** The instantaneous
  solver in `relay.py` has no notion of pull-in delay, so E would close at
  the same instant as K and no pulse would exist. The buzzer and E are
  therefore stepped in the discrete-time model, and their contact states are
  frozen while the rest of the circuit (the counter latches) is solved
  electrically. The pulse itself is still a real series contact network.
* **The buzzer is the discrete-time model**, not a fixed-point circuit: it
  deliberately never settles, exactly as in `clock.py`.
* **No START switch relay** is placed in the circuit; the buzzer model stops
  when `start` is released, as in `clock.py`. The buzzer is counted as one
  relay.
* **Reset is applied between ticks**, with the clock not running. It wins
  over the latch inputs by cutting the coil supply, not by a race.
* **Power-on is not a valid count state.** The first reset in the
  constructor is what makes the initial value 0; without it the solver's
  all-released seed settles to an arbitrary value (14 was observed during
  development).
