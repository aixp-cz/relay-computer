# Unified machine: one relay ring, two programs, selected by a relay

`relay/unified_machine.py` runs **both** the multiply program and the sum
program on the **same** relay hardware. The only thing that changes between
them is the state of one `P` relay; every program-dependent value is a
contact mux of the form

```
(P.NO and programA) or (P.NC and programB)
```

`P` energised (`P_SEL = 1`) selects MULTIPLY, `P` released (`P_SEL = 0`)
selects SUM.

Run from the repository root:

```
python relay/unified_machine.py --test
python relay/unified_machine.py --run multiply
python relay/unified_machine.py --run sum
```

`--test` prints:

```
MULTIPLY MATCH
SUM MATCH
UNIFIED OK
NO SEEDS
TOTAL RELAYS 132
```

`--run multiply` ends with `3 * 5 = 15`; `--run sum` ends with
`1+2+3+4+5 = 15`.

## The shared ring

Both programs are written count-up so they have the same shape:

```
LDI_A -> LDI_C -> ALU -> INC -> BRANCH -> (ALU | OUT) -> HLT
        A = 0     C = init  A += op  C += 1  C != const ? ALU : OUT
```

| program | C preload | ALU operand | C compare | result |
|---|---:|---|---:|---|
| MULTIPLY | 0 | `3` | `5` | `3 * 5 = 15` |
| SUM | 1 | `C` | `6` | `1+2+3+4+5 = 15` |

The ring is the one-hot K/M master/slave ring used by `sequencer.py`,
`reset_machine.py` and `sum_machine.py`: the `M` bank loads the next state
while STEP is low, the `K` bank copies `M` while STEP is high. The
`BRANCH -> ALU` / `BRANCH -> OUT` decision is made by the `CMP` relay's
contacts.

## The relay ROM

For the 4-bit ALU operand, each bit `i` is built from three nodes:

* `AOP_i` – the MULTIPLY source. Ring contacts pull it to VCC in states
  where the MULTIPLY operand bit is 1 and to GND otherwise.
* `BOP_i` – the SUM source. Same idea with the SUM operand table, except in
  the `ALU` state, where a series `K_ALU.NO - C_i` contact makes `BOP_i`
  follow the C register bit.
* `OP_i` – the mux output: `P.NO` connects `AOP_i`, `P.NC` connects `BOP_i`.

The compare constant is handled the same way. `5 = 0101` and `6 = 0110`
share bits 2 and 3 and differ in bits 0 and 1, so the `CMP` equality chain is

```
VCC - C2.NO - C3.NC - [(P.NO & C0.NO) | (P.NC & C0.NC)]
                    - [(P.NO & C1.NC) | (P.NC & C1.NO)] - CMP.coil - GND
```

The two varying constant bits are therefore chosen by `P` contacts.

The ROM adds **no relays of its own**: `AOP_i`, `BOP_i`, `OP_i`, the constant
nodes and the control-field buses are all plain nodes wired from existing
contacts on the ring, register and `P` relays.

## What is relay logic, what is Python

Relay contacts implement:

* the one-hot K/M state ring and its next-state wiring, including the
  `BRANCH` decision,
* the `C == 5 / 6` compare chain, with the constant selected by `P` contacts,
* the 4-bit ALU operand mux (`3` vs `C`), selected by `P` contacts,
* the per-state control-field decode (`A_LOAD`, `C_LOAD`, `ALU_OP`, `OUT`,
  `HLT`, `BRANCH`), driven from the one-hot ring,
* the shared RESET line and the no-seed start chain,
* the 4-bit adder and the A/C registers.

Python only:

* drives the **STEP clock** (one pulse per instruction), as in
  `full_machine.py` / `reset_machine.py`,
* drives the **program-select** node `P_SEL` (the program switch),
* routes settled values into the adder inputs and the register D/LOAD
  lines, the same documented simplification `sequencer.py` and
  `reset_machine.py` use,
* reads the relay-decoded control nodes and the operand bus, then performs
  the register transfer.

There is no `if program == ...` anywhere in the execution path: `_execute`
only reads levels that the relay network settled. The only program-dependent
Python actions are driving `P_SEL` and the plain-Python reference emulation
used to check the trace.

## No seeds

`reset()` drives `P_SEL`, asserts RESET on an unsolved circuit (`solve_from`
starts with every relay released), checks that every memory relay dropped to
0, then releases RESET. The start chain (RESET released AND ring empty) sets
the `LDI_A` token, so the ring starts deterministically without a seed. No
latch state is injected anywhere.

## Relay count

132 relays:

| block | relays |
|---|---:|
| 4-bit adder | 40 |
| A/C registers (8 reset-capable D latches) | 40 |
| 7 K state latches | 21 |
| 7 M state latches | 21 |
| next-state relays (`LDI_C`..`HLT`) | 6 |
| `P` program-select relay | 1 |
| `CMP` compare relay | 1 |
| RESET relay | 1 |
| STEP clock relay | 1 |
| **total** | **132** |

## Simplifications (honest list)

* The clock is a Python STEP pulse, not a relay oscillator.
* Datapath value routing (adder inputs, register D and LOAD lines) is done
  by Python drivers, exactly as in `sequencer.py` / `reset_machine.py`; the
  adder and registers themselves are relay circuits that settle by contact
  logic.
* The ROM is a contact mux, not a relay array with one coil per ROM bit. The
  fields that are identical for both programs (`A_LOAD`, `C_LOAD`, `ALU_OP`,
  `OUT`, `HLT`, `BRANCH`) are decoded straight from the one-hot ring; only
  the fields that actually differ (the 4-bit ALU operand and the two
  compare-constant bits) go through the `P` mux.
* `BRANCH_TARGET` is not a separate ROM field: the branch target is the
  `CMP` relay's NO/NC contacts in the next-state wiring, which is the same
  contact-level selection.

Nothing is faked: `--test` compares the full `(state, A, C)` trace of each
relay run against a plain Python emulation of the selected program, and
requires the final `A` and `OUT` to be 15 for both.
