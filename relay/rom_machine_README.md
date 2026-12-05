# Relay instruction ROM machine

`relay/rom_machine.py` is the third step of the relay machine series:

| file | control unit |
| --- | --- |
| `machine.py` | Python micro-control, relay datapath |
| `sequencer.py` | relay ring, hardwired control lines |
| `unified_machine.py` | relay ring + a two-way contact mux for two programs |
| **`rom_machine.py`** | **relay ring + a real bit-per-cell relay ROM for three programs** |

The ring shape is the same as in `unified_machine.py`:

```
LDI_A -> LDI_C -> ALU -> INC -> BRANCH -> (ALU | OUT) -> HLT
```

The datapath is the verified relay adder from `relay.py`, the A/C registers
and the RESET/start chain from `machine.py` / `reset_machine.py`.  Only the
standard library is used.

## The ROM

The one-hot ring state is the ROM address.  Every instruction-word bit of
every address in every program bank is one relay:

```
cell(address, bank, bit):
    coil = ROWSEL(address, bank) -> GND     energised when address AND bank
    NO   = VCC -> CTRL.bit                 if the stored bit is 1
    NO   = CTRL.bit -> GND                 if the stored bit is 0
```

`ROWSEL(address, bank)` is a node fed from the active ring relay through two
contacts of the program-select relays `P0`, `P1`:

| program | bank contacts |
| --- | --- |
| 1 MULTIPLY | `P0.NO & P1.NC` |
| 2 SUM | `P0.NC & P1.NO` |
| 3 THIRD | `P0.NO & P1.NO` |

Exactly one address line and one bank line are active, so exactly one cell
per bit closes.  A cell storing 1 pulls its control line to VCC, a cell
storing 0 pulls it to GND: every control line is a settled relay level.
`P0` and `P1` are the only bank-selection relays (2 relays, 3 programs).

### Instruction word (15 bits)

| field | meaning |
| --- | --- |
| `A_LOAD` | clock the A register |
| `C_LOAD` | clock the C register |
| `ALU_ADD` | the loaded value is adder output (otherwise the operand) |
| `BRANCH` | ring state BRANCH |
| `OUT` | copy A to the output |
| `HLT` | halt |
| `OP_SRC_C` | ALU operand source: C register instead of the constant |
| `OP0..OP3` | operand constant |
| `CMP0..CMP3` | compare constant for the branch |

### Size

```
ROM SIZE 7x15         7 addresses x 15 bits per bank
ROM CELLS 315         7 x 15 x 3 banks, one relay per cell
```

## Relay count

```
adder (relay.py)                40
A/C registers (2 x 4 x 5)       40
RESET relay                     1
STEP clock relay                1
ring K latches (7 x 3)          21
ring M latches (7 x 3)          21
next-state relays N             6
program-select relays P0, P1    2
ROM cells                     315
compare (4 CC + CMP)            5
operand mux (OPC + 4 OC)         5
                              ---
TOTAL RELAYS                  457
```

## Programs

All three use the same ring and the same ROM fields; only the stored words
differ.

| # | name | loop body | stop | result |
| --- | --- | --- | --- | --- |
| 1 | MULTIPLY | `A += 3`, `C += 1` | `C == 5` | `A = 15` (3 * 5) |
| 2 | SUM | `A += C`, `C += 1` | `C == 6` | `A = 15` (1+2+3+4+5) |
| 3 | THIRD | `A += 4`, `C += 1` | `C == 3` | `A = 12` (4 * 3) |

Program 2 starts with `C = 1` (LDI_C operand 1); programs 1 and 3 start with
`C = 0`.

## Execution path

`RomMachine._execute` reads only relay-settled levels:

* `A_LOAD`, `C_LOAD`, `ALU_ADD`, `OUT`, `BRANCH`, `HLT` from ROM control
  lines,
* the ALU operand from the adder B input, which is driven by a relay mux
  (`OP_SRC_C ? C : ROM operand constant`),
* the compare constant through four sense relays (`CC0..CC3`) into the
  `CMP` relay.

There is no `if program == ...` in the execution path.  The program is
selected once at boot by driving the `SEL0`, `SEL1` switch nodes; from then
on the bank contacts decide which ROM words are addressed.

## Clock and documented simplifications

* **Clock:** the `STEP` pulse is driven by Python (`_pulse`), exactly as in
  `reset_machine.py` / `unified_machine.py`.  The ring, the branch, the ROM,
  the operand mux and the compare are relay contacts.
* **Datapath routing:** Python transports settled levels between relay
  blocks: it drives the adder A input with the current A register value, and
  it drives the register D inputs / LOAD line with the settled operand or
  adder sum.  The adder and registers themselves are relay circuits.  This
  is the same simplification the earlier machines use.
* **No seeds:** `reset()` asserts RESET with no latch seed, releases it, and
  the start chain sets the LDI_A token.  Subsequent settles continue from the
  previous relay state (the fixed point of memory), not from a program seed.

No fallback / word-width reduction was needed: all 15 instruction-word bits
are real addressed ROM cells.

## Verification

`python relay/rom_machine.py --test` runs all three programs from a cold
RESET with no seed, compares the full `(state, A, C)` traces against a plain
Python emulation, and checks the final A/OUT:

```
ROM OK
PROGRAM 1 MATCH
PROGRAM 2 MATCH
PROGRAM 3 MATCH
NO SEEDS
ROM SIZE 7x15
ROM CELLS 315 (7 addresses x 15 bits x 3 banks)
TOTAL RELAYS 457
```

`python relay/rom_machine.py --run 1|2|3` prints the relay trace of one
program and ends with its result, e.g. `THIRD 4 * 3 = 12`.
