# reset_relay_computer.py

The buzzer-clocked relay computer with a **no-seed RESET / start chain**.

`relay_computer.py` was the last machine in the series without a reset line:
it powered on from latch seeds (the ring's LDI token and `C = 5`).  This module
adds the contact-level reset from `reset_machine.py` to that same machine,
without changing any existing file.

```text
python relay/reset_relay_computer.py --test   # checks
python relay/reset_relay_computer.py --run    # 3 * 5, one line per period
```

Only the standard library is used.  Run from the repository root.

## What is reused and what is new

| Piece | Source |
| --- | --- |
| Buzzer clock, rising-edge detector, phase inverter | `relay_computer.py` (inherited) |
| One-hot K/M state ring, two-phase shadow/carry datapath | `relay_computer.py` / `full_machine.py` (inherited) |
| RESET relay in every latch supply, start chain | `reset_machine.py` (`sr_latch_reset`, `d_latch_reset`) |
| Multiply program and reference trace | `machine.multiply_program`, `machine.emulate` |

`ResetRelayComputer` subclasses `RelayComputer` and overrides only the memory
cells: the ring K/M latches, the shadow register, the carry latch and the A/C
register bits are rebuilt with a RESET NC contact in series with each coil
supply.  The clock, the ring logic and every datapath contact are untouched.
The reset relay is the only added relay (`161 -> 162`).

```mermaid
flowchart LR
    B[Buzzer K] --> E[Edge relay E]
    B --> S[STEP = K and not E]
    E --> S
    S --> P[PHASE = not STEP]
    S --> R[Ring K/M]
    P --> R
    R --> D[Two-phase datapath<br/>A/C, shadow, carry]
    D --> R
    RST[RESET relay] -. NC in every latch supply .-> R
    RST -. NC in every latch supply .-> D
    START[Start chain<br/>RESET released and ring empty] --> R
```

## Program

The original multiply program is used:

```text
LDI 0      A = 0, C = 5
ADD 3      A = A + 3 + carry
DEC C      C = C - 1
JNZ C, 1   repeat while C != 0
OUT
HLT
```

`C = 5` is **not seeded**.  The LDI micro-op loads it itself: the C LOAD line is
extended to `DEC or LDI`, and the C D inputs for the bits of 5 are wired to VCC
while LDI is active (released inputs read as 0).  The trace is compared with
`machine.emulate` on exactly this program.

## Reset target

While RESET is held, every memory latch -- ring K/M, A/C register bits, shadow
and carry -- is forced to 0.  When RESET is released the start chain
(`RESET released AND all K.NC`) sets the LDI token, so the ring deterministically
starts in its first state.

The clock rests in phase W (`STEP = 0`), so the same settle that starts the ring
also executes the LDI instruction.  The observable post-reset state is therefore
`LDI` with `A = 0` and `C = 5` (the program's own preload); with RESET still held,
C is 0 like every other latch.  RESET is asserted with the buzzer at rest
(K and E released) -- that is a clock phase, not a latch seed.

## Verified output

```text
RESET OK (8 arbitrary states)
NO SEEDS
RELAY COMPUTER RESET OK 15
TRACE MATCH
BUZZER PERIOD 5
PERIODS TO HLT 18
TOTAL RELAYS 162
```

`--run` prints one line per instruction period (`p00 LDI ...` .. `p17 HLT ...`)
and ends with `3 * 5 = 15`.

## Simplifications / notes

* The buzzer relay and the edge relay are the discrete-time devices from
  `clock.py` / `clocked_counter.py`; their contacts are frozen in each
  fixed-point solve.  This is inherited from `relay_computer.py`.
* `RelaySequencer` owns an `AccumulatorMachine` rather than inheriting from it,
  so the A/C register cells already exist by the time this subclass runs.  They
  are removed and rebuilt on the same node names with reset-capable latches;
  the datapath contacts are unchanged because they reference nodes, not relays.
* The start chain uses the same self-clearing LDI `K.NC` chain as
  `ResetMachine._build_start`.
* RESET is driven from Python (`circuit.drive`) during reset, exactly as in
  `reset_machine.py`; no clock node is driven from Python while the machine
  runs.
