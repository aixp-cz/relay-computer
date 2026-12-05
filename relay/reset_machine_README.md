# Reset line for the sequencer ring

`reset_machine.py` brings the whole machine to a known state **without
seeding any latch**, then runs a count-up version of the `3 * 5` program.

Run from the repository root:

```
python relay/reset_machine.py --test
python relay/reset_machine.py --run
```

`--test` prints `RESET OK`, `NO SEEDS`, `PROGRAM OK 15`, `TRACE MATCH` and
`TOTAL RELAYS 128`. `--run` prints one line per state and ends with
`3 * 5 = 15`.

## What is new

Compared with `sequencer.py` / `full_machine.py`:

* **One RESET relay** (`RST`, coil `RESET`–`GND`) has its NC contact in the
  coil supply of every memory latch: the six K state latches, the six M
  state latches and the eight A/C register latches.
* **A start chain** sets the first state token when RESET is released.
* **No C = 5 preload.** The counter starts at 0 and counts up; C = 5 is
  detected by relay contacts and the JNZ5 state branches on it.

## Reset contacts

Every latch is `sr_latch_reset()` (the same cell as
`clocked_counter.sr_latch_reset`):

```
VCC - S.NO - P                VCC - K.NO - P          (set / hold)
P - R.NC - X - RST.NC - XR - K.coil - GND             (reset / global reset)
K.NO : VCC - Q               K.NC : Q - GND           (read-out)
```

* `RST.NC` is in series with the coil of **every** K, M and register latch.
  While `RESET` is energised the coil has no supply, so the latch is forced
  to 0 regardless of S, R or the hold contact.
* The registers are `d_latch_reset()` cells, which wrap the same
  `sr_latch_reset()` and therefore share the same `RST.NC` contact.
* `R` is reset-dominant over `S` while `RST` is released, as in
  `machine.sr_latch`.

## Start contacts

```
VCC - RST.NC - m - K.LDI.NC - K.ADD.NC - ... - K.HLT.NC - K.LDI.s
```

The chain is high only when RESET is released **and** the ring is empty
(every K latch released, so every K.NC is closed). It drives the S input of
the LDI latch. As soon as LDI is set its own `K.NC` opens, so the start
pulse is self-clearing; from then on the ring runs from its next-state
logic. No M latch is seeded: with STEP low the M latches simply load the
next state (ADD) from the combinational logic.

## C = 5 compare contacts

The C register bits are sensed by four relays and wired as

```
VCC - C0.NO - m0 - C1.NC - m1 - C2.NO - m2 - C3.NC - C5.coil - GND
```

that is the relay expression `C0 . ~C1 . C2 . ~C3`, true exactly for
C = 0101 = 5. The `C5` relay contacts are then used by the next-state logic:

```
ADD = LDI or (JNZ5 and not C5)
INC = ADD
JNZ5 = INC
OUT = JNZ5 and C5
HLT = OUT or HLT
```

## Program

```
LDI    A = 0, C = 0
ADD    A = A + 3
INC    C = C + 1
JNZ5   if C != 5 goto ADD
OUT    out = A
HLT
```

After five ADD/INC passes C = 5 and A = 15, so the branch falls through to
OUT and HLT. `emulate()` is a plain Python model of the same program and the
relay trace is compared against it (`TRACE MATCH`).

## Clock

The clock is a **Python STEP pulse**, as in `full_machine.py`: `_pulse()`
drives `RM.STEP` high and then low. The ring is the master/slave ring from
`sequencer.py` (M loads while STEP is low, K copies M while STEP is high).
The state ring, the branch, the reset and the start logic are relay
contacts. `RESET` and `RM.STEP` are the only control nodes driven from
Python; no phase clock or decoder node is driven.

## Simplifications

* The datapath values between the adder and the registers are routed by
  Python, exactly as `sequencer.py` still does. The adder and the registers
  are relay circuits, but the `A`/`C` D inputs and LOAD lines are driven by
  the harness rather than decoded from contacts.
* The counter increments from 0 rather than being preloaded, so the
  multiply loop is `n` ADD/INC pairs instead of a decrementing counter.
* The carry out of the 4-bit adder is asserted to be 0 for every operation
  (the largest value is 15), so no carry latch is needed.
* Solver warm starts (`solve_from` seeded with the previous fixed point) are
  used while running so the latches hold between steps. That is not a
  construction seed: `reset()` is solved from the all-released state with no
  seed at all, which the test asserts (`NO SEEDS`).

## Relay count

| block | relays |
| --- | ---: |
| 4-bit ripple-carry adder | 40 |
| RESET relay | 1 |
| A register (4 reset D latches) | 20 |
| C register (4 reset D latches) | 20 |
| K state latches (6 x S/R/K) | 18 |
| next-state relays (ADD..HLT) | 5 |
| M state latches (6 x S/R/K) | 18 |
| STEP clock relay | 1 |
| C = 5 sense relays + C5 | 5 |
| **total** | **128** |
