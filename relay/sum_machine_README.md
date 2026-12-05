# Sum machine: a second program on the same relay hardware

`relay/sum_machine.py` runs a different program from the multiply machine,
on the same relay datapath, to show that the machine is *programmable*: the
program lives in the control wiring, not in the arithmetic hardware.

Program:

```
LDI_A   A = 0
LDI_C   C = 1
ADD     A = A + C
INC     C = C + 1
JNZ6    if C != 6 goto ADD else goto OUT
OUT     out = A
HLT     stop
```

`C` counts 1, 2, 3, 4, 5 and `A` accumulates 1+2+3+4+5 = 15.

Run from the repository root:

```
python relay/sum_machine.py --test
python relay/sum_machine.py --run
```

`--test` prints:

```
RESET OK (8 arbitrary states)
NO SEEDS
SUM MACHINE OK 15
TRACE MATCH
TOTAL RELAYS 135
```

`--run` prints one line per state and ends with `1+2+3+4+5 = 15`.

## What is relay logic, what is Python

Relay contacts implement:

* the one-hot K/M state ring (master/slave SR latches, `sequencer.py`),
* the next-state wiring, including the `JNZ6` branch,
* the `C == 6` compare: `C1 . C2 . ~C0 . ~C3` (6 = 0110) as a contact chain,
* the shared RESET line and the no-seed start chain (`reset_machine.py`),
* the 4-bit adder (`relay.build_adder`) and the A/C registers (`machine.py`).

Python only:

* drives the **STEP clock** (one pulse per instruction, as in
  `full_machine.py` / `reset_machine.py`),
* routes values into the adder inputs and register D/LOAD lines, the same
  documented simplification `sequencer.py` uses (the registers and adder
  themselves are still relay circuits that settle by contact logic).

No latch is seeded: `reset()` asserts RESET on an unsolved circuit, every
memory relay drops to 0, and releasing RESET lets the start chain set the
`LDI_A` token. `--test` also resets 8 arbitrary (illegal) latch states.

## Relay count

135 relays:

| block | relays |
|---|---|
| 4-bit adder | 40 |
| 7 K state latches | 21 |
| 7 M state latches | 21 |
| next-state relays (`LDI_C`..`HLT`) | 6 |
| `C == 6` compare | 5 |
| RESET relay | 1 |
| STEP clock relay | 1 |
| A/C registers (8 D latches) | 40 |

## "Programmable" = same architecture, different ring

The multiply program (`sequencer.py` / `reset_machine.py`) uses the ring

```
LDI -> ADD -> DEC -> JNZ -> OUT -> HLT      (JNZ loops back to ADD while C != 0)
```

The sum program uses

```
LDI_A -> LDI_C -> ADD -> INC -> JNZ6 -> OUT -> HLT
                        ^          |
                        +-- C != 6-+         (C == 6 -> OUT)
```

Both rings are built from the *same* pieces: a pair of one-hot latch banks
(K visible, M next), a next-state relay per reachable state, the same
master/slave STEP interlock, and branch contacts that steer the token. What
changes between the two programs is only:

* the list of states in the ring,
* the next-state wiring (which contact feeds which N coil),
* the compare chain (`C == 0` / `C == 5` vs `C == 6`),
* the two-line `_execute` action per state.

The adder, the registers, the reset line and the clock are untouched. That is
what "programmable" means here: the control ring is data that can be rewired
into a different program while the datapath stays the same. The multiply and
sum rings are the same machine wearing two different programs.

## Simplifications (honest list)

* The clock is a Python STEP pulse, not a relay oscillator.
* Datapath value routing (adder inputs, register D and LOAD lines) is done
  by Python drivers, exactly as in `sequencer.py`; `full_machine.py` shows
  how far that can be pushed into contacts.
* The A/C register preload is not a seed here: `LDI_A` / `LDI_C` load 0 and 1
  through the normal register LOAD path after reset.

Nothing is faked: the `--test` trace is compared against a plain Python
emulation of the same program, and the reset test starts from arbitrary
latch states.
