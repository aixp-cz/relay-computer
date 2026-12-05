# Relay memory and a 4-bit accumulator machine

Extends the contact-level simulator and 4-bit adder in `relay.py` with relay
memory and a small accumulator machine. Standard library only.

```bash
python relay/machine.py --test   # exhaustive memory tests + program check
python relay/machine.py --run    # trace 3 * 5
```

`relay.py` and its `README.md` are unchanged; everything here lives in
`machine.py`.

## Model recap

A circuit is a set of named nodes (`VCC`, `GND` are special). A relay has a
coil between two nodes and any number of NO/NC contacts. Closed contacts are
wires; a relay is energized when `VCC` reaches one coil terminal and `GND` the
other. `relay.solve()` iterates from *every relay released* to a fixed point.

## Why a seeded solver

A latch holding its value is a fixed point that cannot be reached from the
all-released start: with `S=R=0`, both "stored 0" and "stored 1" are stable.
`solve_from()` in `machine.py` is exactly `relay.solve()`'s iteration (same
energisation rule, same oscillation detection), only starting from a given
relay state. Combinational checks still use `relay.solve()`.

## Part 1 - memory

### SR latch (`sr_latch`) - reset dominant

Three relays: `S` (coil `S-GND`), `R` (coil `R-GND`), `K` (memory relay, coil
`X-GND`).

| contact | connects | role |
|---|---|---|
| `S.NO` | `VCC - P` | set pulls the common node up |
| `K.NO` | `VCC - P` | hold: the relay keeps itself pulled up |
| `R.NC` | `P - X` | reset opens the only path to the coil |
| `K.NO` | `VCC - Q` | buffered read-out |
| `K.NC` | `Q - GND` | buffered read-out |

With `R=1` the coil loses its supply regardless of `S` or the hold contact,
so **reset wins** for `S=R=1`. Verified exhaustively over
`S, R, previous-Q` (8 cases):

| S | R | Q |
|---|---|---|
| 1 | 0 | 1 |
| 0 | 1 | 0 |
| 0 | 0 | holds previous |
| 1 | 1 | 0 (reset dominant) |

### D latch (`d_latch`)

Two sense relays `D`, `EN` gate the SR latch inputs:

- set: `VCC - D.NO - EN.NO - S`
- reset: `VCC - D.NC - EN.NO - R`

`EN=0` leaves both `S` and `R` floating, so the SR latch holds. Verified for
all `D, EN, previous-Q`: `Q = D` while `EN=1`, `Q` holds while `EN=0`.
Five relays per latch (2 sense + 3 SR).

### 4-bit register (`register4`)

Four D latches sharing one `LOAD` line. Verified exhaustively: for each of 16
values, load it, release `LOAD`, and check the output stays put while the four
data inputs sweep all 16 other values.

## Part 2 - accumulator machine

### Datapath

`build_adder()` from `relay.py` is the 4-bit datapath (`A + operand + carry`).
Two 4-bit relay registers hold `A` (accumulator) and `C` (counter). The adder
inputs and register data inputs are driven by the control unit, and register
values are read back from the register outputs (`A.q0..3`, `C.q0..3`).

### Clock and control unit - honestly Python

The clock and control unit are Python, not relays: a relay sequencer is
future work. What is *not* Python:

- every arithmetic result comes from the relay adder (`adder()`),
- every register write goes through the relay register (`load()`: `LOAD`
  high, solve, `LOAD` low, solve), and
- register state between cycles is held by the latches: each solve is seeded
  with the previous relay state, so a released `LOAD` really holds the value
  in the relay fixed point.

The one-bit carry flag and the program counter live in the Python control
unit.

### Instruction set (one instruction per clock)

| instruction | effect |
|---|---|
| `LDI n` | `A = n` |
| `ADD n` | `A = A + n + carry`, `carry = Cout` |
| `DEC reg` | `reg = reg - 1 mod 16` (via the adder: `reg + 15`) |
| `JNZ reg addr` | jump to `addr` if `reg != 0` |
| `OUT` | output `A` |
| `HLT` | stop |

`C` in `ADD n` is the **carry flag**, not the counter `C`. Adding the counter
would give `A+n+C` = 14 at the end of the demo (5, 4, ... folded in), not 15.
`DEC reg` uses the adder with `B=15` and carry-in 0: `reg + 15 = reg - 1`.
(Carry-in 1 would give `reg + 16 = reg`, a no-op.)

### Program

The counter has no "load" instruction in this instruction set, so it is
preloaded (`C = n`) at boot; the program itself is:

```
0: LDI 0        A = 0
1: ADD 3        A = A + 3 + carry
2: DEC C        C = C - 1
3: JNZ C 1      repeat while C != 0
4: OUT
5: HLT
```

Five passes give `A = 3, 6, 9, 12, 15` and `C = 4..0`, then `OUT`.

## Relay counts

- 4-bit adder: **40**
- two 4-bit registers: **40** (5 relays per D latch x 4 x 2)
- machine total: **80**

## Results

```
$ python relay/machine.py --test
LATCH OK
D_LATCH OK
REGISTER OK
PROGRAM OK 15
TOTAL RELAYS 80 (adder 40 + registers 40)

$ python relay/machine.py --run
PC=00  LDI 0       A= 0  C= 5  relays=4
PC=01  ADD 3       A= 3  C= 5  relays=16
...
PC=05  HLT         A=15  C= 0  relays=34
3 * 5 = 15
```

`--test` also compares the full per-instruction trace `(PC, instruction, A, C)`
against a plain Python emulation of the same program.

## Simplifications

- The D latch is 5 relays: two sense relays feed the SR latch directly,
  instead of separate AND/NOT gates computing `D & EN` and `~D & EN`.
- The adder and registers share one `Circuit`, but the data path between them
  (register output to adder input, adder sum to register input) is wired by
  the Python control unit, not by relay contacts. Wiring them directly would
  create a combinational loop while `LOAD` is high (the register would chase
  its own incrementing sum), which is exactly what a clocked machine avoids
  by sampling at an edge.
- The counter is preloaded at boot, as noted above.
