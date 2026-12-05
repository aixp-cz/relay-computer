# Relay sequencer for the accumulator machine

Replaces the Python `if/elif` control unit of `machine.AccumulatorMachine`
with a hardwired relay sequencer. Standard library only.

```bash
python relay/sequencer.py --test   # checks + relay counts
python relay/sequencer.py --run    # trace 3 * 5
```

`relay.py`, `machine.py` and `clock.py` are unchanged; everything here lives
in `sequencer.py`.

## What is relay and what is Python

| part | implementation |
|---|---|
| clock / STEP pulse | **Python** (`--test` / `--run` drive the `STEP` node) |
| state ring, next-state branch, control decode | **relay** coils and contacts |
| adder, A/C registers, C-zero detect | **relay** |
| wiring values between register, adder and control lines | **Python**, exactly as in `machine.py` |
| carry flag, OUT value, program boot | **Python** variables |

The sequencer really decides the next state: `JNZ` branches through relay
contacts of the `C` register bits, not through a Python `if`. Python only
reads the relay-decoded control lines (`A_LOAD`, `C_LOAD`, `ADD_EN`,
`DEC_EN`, `HALT`, ...) and calls the existing relay datapath operations.

## The state ring

Six states, one relay per state in the visible bank:

```
LDI -> ADD -> DEC -> JNZ -> ADD   (C != 0)
                        \-> OUT -> HLT
HLT -> HLT
```

Three relay banks:

- **K** (slave, committed): 6 one-hot SR latches. They update while `STEP`
  is high and hold while `STEP` is low. These are the visible state relays.
- **M** (master, next): 6 one-hot SR latches. They update while `STEP` is
  low and hold while `STEP` is high.
- **N** (combinational next-state relays): `ADD`, `DEC`, `JNZ`, `OUT`,
  `HLT`.

A STEP pulse is `high, settle, low, settle`. While high, K copies M and M is
frozen; while low, M recomputes from K and K is frozen. Each bank is frozen
while the other moves, so one pulse advances exactly one state - there is no
cascade through the ring even though the solver is a fixed point, not a
timed simulation.

Next-state logic (contacts on the K relays):

```
N.ADD = K.LDI or (K.JNZ and C != 0)
N.DEC = K.ADD
N.JNZ = K.DEC
N.OUT = K.JNZ and C == 0
N.HLT = K.OUT or K.HLT
```

`LDI` is never re-entered, so it has no N relay.

## C-zero detection and the branch

Four sense relays are driven by `C.q0..q3`. The `CZ` coil is fed through
their four **NC** contacts in series:

```
VCC -- CZ.b0.NC -- CZ.b1.NC -- CZ.b2.NC -- CZ.b3.NC -- CZ.coil -- GND
```

So `CZ` is energised exactly when `C == 0`. The branch uses its contacts:
`N.OUT` is gated by `CZ.NO`, `N.ADD` by `CZ.NC`.

## Control-line decode

The K state relays decode the control lines with contacts only (no extra
relays):

```
A_LOAD = LDI or ADD        C_LOAD = DEC
ADD_EN = ADD               DEC_EN = DEC
HALT   = HLT               (also LDI_EN, OUT_EN, JNZ)
```

## Relay counts

| block | relays |
|---|---:|
| 4-bit adder (`relay.build_adder`) | 40 |
| A and C registers (2 x 4 D latches x 5) | 40 |
| **machine subtotal** | **80** |
| STEP relay | 1 |
| C sense relays + CZ | 5 |
| N next-state relays | 5 |
| M bank (6 SR latches x 3) | 18 |
| K bank (6 SR latches x 3) | 18 |
| **sequencer subtotal** | **47** |
| **total** | **127** |

## Results

```
$ python relay/sequencer.py --test
SEQUENCER OK 15
CONTROL MATCH
TOTAL RELAYS 127
MACHINE RELAYS 80  SEQUENCER RELAYS 47
```

`CONTROL MATCH` means the per-state trace `(state, A, C)` of the relay
sequencer equals both `machine.emulate` and `machine.run_program` on
`multiply_program()`:

```
LDI A= 0 C=5   ADD A= 3 C=5   DEC A= 3 C=4   JNZ A= 3 C=4
ADD A= 6 C=4   DEC A= 6 C=3   JNZ A= 6 C=3
ADD A= 9 C=3   DEC A= 9 C=2   JNZ A= 9 C=2
ADD A=12 C=2   DEC A=12 C=1   JNZ A=12 C=1
ADD A=15 C=1   DEC A=15 C=0   JNZ A=15 C=0
OUT A=15 C=0   HLT A=15 C=0
```

The first `JNZ` rows have `C != 0` and return to `ADD`; the last `JNZ` has
`C == 0` and goes to `OUT` - that decision is made by the `CZ` relay
contacts.

## Simplifications and honest limits

- **Clock is Python.** The STEP level is driven by Python. The relay logic
  sees a level, not a physical edge; the master/slave banks supply the edge
  behaviour.
- **Two relays per state, not one.** The visible ring is one relay per
  state, but the edge-triggered ring needs a second (master) bank. With real
  relay pull-in/drop-out delays a single bank could be clocked directly; the
  fixed-point solver has no delays, so a master/slave pair is the honest way
  to stop a cascade.
- **Datapath steering is Python.** `machine.adder()` and `machine.load()`
  drive the adder inputs and register data inputs from Python values, as
  they already do in `machine.py`. The arithmetic and storage are relay; the
  wires between them are Python. Wiring them directly with contacts would
  create a combinational loop while `LOAD` is high (`A := A + 3` has no fixed
  point), which is exactly what a clocked machine avoids by sampling.
- **Carry is a Python variable.** For `3 * 5` it stays 0 (the maximum is
  15), so no relay carry latch is needed.
- **OUT is captured in Python.** It reads the relay-held A register; there
  is no separate relay output register.
- **C is preloaded at boot**, since the instruction set has no load-C
  instruction.
- **Power-on seeds the LDI latch once**, because the ring has no reset line
  (the same idea as `machine.boot`).
