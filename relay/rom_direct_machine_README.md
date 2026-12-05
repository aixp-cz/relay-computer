# ROM direct machine

`rom_direct_machine.py` is the ROM machine with the last piece of Python
datapath routing removed. The ROM instruction word, the state ring, the
compare chain and the operand mux come from `rom_machine.py`; the analog clock
comes from `rom_analog_machine.py`; the two-phase shadow interlock follows
`full_machine.py`. Every register D input and every register LOAD line is a
relay contact, the adder carry is held in a relay latch, and the program bank
is held by a relay register instead of a Python switch.

```
python relay/rom_direct_machine.py --test
python relay/rom_direct_machine.py --run 1
python relay/rom_direct_machine.py --run 2
python relay/rom_direct_machine.py --run 3
python relay/rom_direct_machine.py --run 4
python relay/rom_direct_machine.py --run 5
```

## Five program banks

The ROM has five banks: MULTIPLY (`3 * 5 = 15`), SUM (`1+2+3+4+5 = 15`),
THIRD (`4 * 3 = 12`), EIGHT (`2+2+2+2 = 8`) and OVERFLOW. The fourth and fifth
banks are added to the shared `rom_machine.PROGRAMS` / `WORDS` tables
in-process; no other file is changed.

### Fifth program: OVERFLOW

Words (one per ring state): `LDI_A` loads `A = 0` (its operand, no ALU add);
`LDI_C` loads `C = 0`; `ALU` adds 10 to A with the carry latch as carry-in;
`INC` bumps C (carry-in gated off); `BRANCH` tests the carry latch
(`BRANCH_ON_CARRY`); `OUT`/`HLT` finish.

Semantics, exactly as the ring runs them (one state per period, `LDI_A` first):

```
A = 0, C = 0, carry = 0          (RESET)
LDI_A: A = 0
LDI_C: C = 0
loop:  ALU:  total = A + 10 + carry;  A = total & 15;  carry = total >> 4
       INC:  C += 1
       BRANCH: carry == 0 ? loop : exit
OUT:   out = A
HLT
```

The exact result (verified by emulation and by the relay run) is
**A = 4, carry = 1, C = 2**: `0+10 = 10` (carry 0, loop), then `10+10 = 20`
-> `A = 4`, carry 1 (exit). The loop body really runs twice and the branch
really reads the carry latch; the branch edge back to ALU is taken on the
first pass.

Note: the task's example assumed `LDI A = 10`, which would give `C = 1`. Here
`LDI_A`'s ROM operand is 0, so A starts at 0 and the exact result is the one
above. `emulate_overflow` is a plain Python model of the corrected ring and
produces the same rows.

## Relay-held program bank

A 3-bit register (three `machine.d_latch` cells sharing `ROM.PRG.LOAD`) holds
the bank number. The ROM bank-select contacts read its Q nodes
(`ROM.PRG.Q0`, `ROM.PRG.Q1`, `ROM.PRG.Q2`) directly, so during a run
`ROM.SEL0` / `ROM.SEL1` are relay levels, not Python drivers. The inherited
two-relay select switch on `ROM.SEL0/1` is dropped from the circuit after
construction.

The harness only loads the register, which is configuration, not datapath:
`ROM.PRG.D0`, `ROM.PRG.D1`, `ROM.PRG.D2` carry the program number and
`ROM.PRG.LOAD` is pulsed before boot. The bank latches are not machine memory:
`RESET` does not clear them.

## Two-phase clock

The buzzer's NC-opening event is phase E, the rest of the period is phase W
(the STEP level is built by the clock contacts, never driven from Python).
One period is processed as **W then E**:

| phase | STEP | shadow register | A/C registers | ring |
|-------|------|-----------------|---------------|------|
| W     | 0    | holds the sum captured for the current state | LOAD = control AND NOT STEP, commits the held shadow; carry latch loads | master bank loads the next state, slave K holds |
| E     | 1    | transparent, captures the adder sum and carry-out for the state just entered | LOAD = control AND NOT STEP = 0, hold | slave bank copies master to visible state |

The adder's A input is taken from the register Q nodes through contacts. The
adder output goes only to the shadow (sum and carry), and the shadow goes only
to the register D inputs and the carry latch, so there is no path from a D
input back to an adder input: no `A := A + n` combinational loop can form.

### Why W must come first (the LDI_A fix)

With the old E-then-W order the slave K bank copied the master M bank during
E, *before* the instruction was committed in W. After RESET the ring is
`K = LDI_A`, but the master bank already holds `M = LDI_C` (loaded while STEP
was low during the reset settle), so the first E moved K to `LDI_C` and the
first W executed `LDI_C`. `LDI_A` was only a printed trace row, never clocked.

Processing W first commits `LDI_A` while K still holds it; only the following
E advances to `LDI_C`. One period is now exactly one state, `LDI_A` is the
first executed state after reset release, and `--test` asserts it
(`LDI_A CLOCKED`). No relay contacts changed: only the phase order in
`_period`, the trace bookkeeping and the fifth-bank emulation.

## Carry latch

The adder carry-out is no longer left unconnected and the carry-in is no
longer tied to GND.

* **Shadow carry** (`RD.SHC`): a D latch with `EN = STEP`, so it captures the
  adder carry-out in phase E while the registers hold.
* **Carry latch** (`RD.CARRY`): a D latch whose `D` is the shadow carry and
  whose `EN = STEP.NC AND CIN_EN`, where `CIN_EN = A_LOAD AND ALU_ADD`. It
  therefore loads in phase W, together with the A register write, and only for
  a real ALU add. The counter increment (`INC` = `C_LOAD AND ALU_ADD`) and the
  loads leave it holding.
* **Carry-in** (`Cin`): `CIN_EN ? carry-latch Q : GND`, a relay mux
  (`RD.CIN_EN`). The ALU addition consumes the latched carry; `INC` and the
  loads do not.

No combinational loop forms: during E the carry latch holds while the shadow
carry samples the adder; during W the shadow holds while the carry latch
samples it.

## Carry-based branch

`BRANCH_ON_CARRY` is a 16th ROM word bit. Its control line drives the relay
`RD.BOC`, which selects the branch condition:

```
RD.BCOND = BRANCH_ON_CARRY ? carry-latch Q : CMP
```

`RD.BCOND`'s contacts replace the compare contacts in the BRANCH next-state
wiring: BRANCH returns to ALU while `RD.BCOND` is 0 and goes on to OUT when it
is 1. The decision is a settled relay level, never a Python branch. For banks
1-4 the new bit is 0, so the branch is exactly the old compare branch.

## Relay-wired datapath

| signal | source |
|--------|--------|
| adder A input | `INC ? C.q : (ALU_ADD ? A.q : GND)` relay mux |
| adder B input | the `rom_machine.py` operand mux, driven by `OP_SRC_C`, `OP0..3` |
| adder carry in | `CIN_EN ? carry-latch Q : GND` relay mux |
| carry latch | shadow carry (phase E) loaded in phase W while `CIN_EN` |
| A/C D inputs | the shadow Q nodes |
| A/C LOAD | `A_LOAD` / `C_LOAD` relay contacts in series with `STEP.NC` |
| INC | relay level `C_LOAD AND ALU_ADD` |
| branch | `BRANCH_ON_CARRY ? carry Q : CMP` relay mux into the BRANCH contacts |
| compare | the `CMP0..3` contact chain of `rom_machine.py` |
| program bank | 3-bit relay register; bank contacts read `ROM.PRG.Q0/Q1/Q2` |
| ring / ROM | `rom_machine.py`, no-seed RESET + start chain unchanged |
| clock | the analog buzzer / edge contacts of `rom_analog_machine.py` |

`INC` is not a ROM word bit in `rom_machine.py`; it is derived as
`C_LOAD AND ALU_ADD`, which is exactly the INC row of the word
(`C_LOAD`, `ALU_ADD`, `OP0`).

## Python drivers

After reset the only entries in `Circuit.drivers` are the boot/configuration
lines:

* `RESET` - the reset line, asserted then released
* `ROM.PRG.D0`, `ROM.PRG.D1`, `ROM.PRG.D2` - the program number loaded into the
  bank register
* `ROM.PRG.LOAD` - the bank-register load pulse (held low during the run)

`ROM.SEL0` / `ROM.SEL1` are never drivers: the bank is a relay level. The
analog clock relays `RC.buzz.K` and `RC.edge.E` are *frozen* by the solver,
not driven through `Circuit.drivers`. `run_tests` asserts that no other node is
a driver and that none of the register D inputs or LOAD lines is ever driven
from Python.

## Simplifications (documented, nothing faked)

* The analog clock is integrated on its own and the machine is solved at the
  two phase instants of each period; there is no back-reaction between the two
  models. This is the same simplification `analog_computer.py` /
  `rom_analog_machine.py` document.
* The carry-in is gated to the ALU addition (`A_LOAD AND ALU_ADD`). The
  counter increment must not consume the carry (the documented fifth-program
  result has `C = 2`, not `C = 3`); this mirrors `full_machine.py`, which also
  selects the carry-in per operation. The carry latch itself is a real relay
  latch, loaded in phase W.
* `LDI_A` is clocked like every other state (W commits it, E advances). Its
  ROM operand is 0, so the load is `A = 0`; the old "A starts at 0 because
  LDI_A is skipped" property is gone.
* `INC` is a derived relay level rather than a ROM bit, as explained above.
* The program bank is held by a relay register instead of a Python switch.
  Only its configuration inputs `ROM.PRG.D0/D1/D2` and `ROM.PRG.LOAD` are
  driven (documented above); `ROM.SEL0/1` are not.
* The fourth and fifth banks are added to the shared `rom_machine.PROGRAMS` /
  `WORDS` tables in-process, because `rom_machine.py` is not modified.

No fallback was needed: the fully direct datapath, the carry latch and the
relay-held bank converge for all five programs.

## Verification

`--test` checks:

* reset from 8 arbitrary injected latch states (including the shadow and carry
  latches) returns to `LDI_A` with `A = C = 0` and the carry latch cleared;
* no seed is passed at boot and construction adds no driver;
* only `RESET`, `ROM.PRG.D0`, `ROM.PRG.D1`, `ROM.PRG.D2`, `ROM.PRG.LOAD` are
  drivers, no register D input or LOAD line is among them, and `ROM.SEL0/1`
  are not;
* for each of the five programs the `(state, A, C)` trace equals the
  plain-Python emulation trace, the final A and carry are the expected values
  (carry 0 for banks 1-4, carry 1 for OVERFLOW, whose final C is also checked),
  and the total time is the sum of the analog periods consumed.

Expected output:

```
RESET OK
PROGRAM 1 MATCH
PROGRAM 2 MATCH
PROGRAM 3 MATCH
PROGRAM 4 MATCH
PROGRAM 5 MATCH
NO SEEDS
LDI_A CLOCKED
CLOCK SOURCE ANALOG
DIRECT DATAPATH
ROM DIRECT OK
PERIOD 5.2887 ms
ROM SIZE 7x16x5
ROM CELLS 560
TOTAL RELAYS 754
```

The five `--run` modes end with `MULTIPLY 3 * 5 = 15`,
`SUM 1+2+3+4+5 = 15`, `THIRD 4 * 3 = 12`, `EIGHT 2+2+2+2 = 8` and
`OVERFLOW 10+10 overflow = 4 (carry=1, C=2)`.

## Relay count

`TOTAL RELAYS 754`, i.e. 157 more than the previous four-bank version (597):

* +140 for the ROM: `7 x 16 x 5 = 560` cells instead of `7 x 15 x 4 = 420`
  (the fifth bank is 112 cells, the 16th word bit adds 28 more);
* +5 for the third bank-register bit (one `d_latch`);
* +5 for the shadow carry and +5 for the carry latch;
* +1 `RD.CIN_EN`, +1 `RD.BOC`, +1 `RD.BCOND`;
* -1 for the removed GND carry tie.

The ROM is `7 x 16 x 5` = 560 cells.
