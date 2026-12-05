# ROM PC machine

`rom_pc_machine.py` turns the one-hot state ring of `rom_direct_machine.py`
into a real stored-program front end: a 3-bit relay **program counter** (PC)
holds the instruction address, a contact-only **3-to-7 address decoder** drives
the ROM row select, and the 19-bit **instruction word** carries a 3-bit branch
target so a taken branch loads the PC instead of incrementing it.

Everything below the address path is kept from `rom_direct_machine.py`: the
direct two-phase E/W datapath (shadow register, carry latch), the relay-held
program bank, the analog buzzer clock, the no-seed RESET/start, and the five
programs.

```
python relay/rom_pc_machine.py --test
python relay/rom_pc_machine.py --run 1
python relay/rom_pc_machine.py --run 2
python relay/rom_pc_machine.py --run 3
python relay/rom_pc_machine.py --run 4
python relay/rom_pc_machine.py --run 5
```

## What replaced what

| `rom_direct_machine.py` | `rom_pc_machine.py` |
| --- | --- |
| 7-state one-hot ring (K/M banks, next-state relays) | 3-bit PC + 3-bit PCN master |
| ring token drives `ROM.ADDR.<state>` | 3-to-7 decoder from PC contacts drives `ROM.ADDR.0..6` |
| next state hard-wired by ring contacts | branch target stored in the ROM word |
| 16-bit word | 19-bit word (`BRANCH_ON_CARRY`, `BT0`, `BT1`, `BT2`) |
| one period = one ring state | one period = one instruction at the PC |

The shared `rom_direct_machine.PROGRAMS` / `SELECT` tables are imported and
read only.

## The PC and PCN

The PC is three `reset_machine.d_latch_reset` cells (`PC.bit0..2`) with Q nodes
`PC.q0..2`. It supports:

* **reset** -- the global RESET relay's NC contact is in every latch coil, so
  RESET forces the PC to 0 with no seed;
* **load** -- the D input of each PC bit is the corresponding PCN Q node;
* **increment** -- computed by contacts on the PC latch relays.

A second 3-bit register, **PCN**, is the master: it latches the next address
during phase W and the PC copies it during phase E. This is the same
master/slave split the old ring used for its M and K banks. Without it,
`D = PC + 1` would ripple through the PC while a phase-long enable stayed high.

### PC + 1 contacts

With `p0..p2` the PC latch relays (`p_i` energised means PC bit `i` is 1):

```
n0 = ~p0
n1 = p0 xor p1
n2 = p2 xor (p0 and p1)          (p0 and p1 = RD.PC.C12)
```

Each `n_i` is a node with a series pull-up and matching pull-downs, for example
the XOR of bit 1:

```
VCC - p0.NO - m - p1.NC - n1     VCC - p0.NC - m - p1.NO - n1
n1  - p0.NO - m - p1.NO - GND    n1  - p0.NC - m - p1.NC - GND
```

### Next-address mux and clocking

```
next_i = TAKEN ? BT{i} : n_i        (TAKEN.NO / TAKEN.NC contacts)
PCN.load = STEP.NC                  (latch next address in W)
PC.load  = STEP.NO  AND  HLT.NC     (copy PCN in E, freeze on HALT)
```

`TAKEN` is a relay: `TAKEN = BRANCH AND COND`, where `COND` is
`BRANCH_ON_CARRY ? ~carry : ~CMP`. The branch is a loop-back branch: it is taken
while the loop condition is still false (`C != compare`, or carry clear for the
overflow bank). `CMP` is the existing compare chain (`C == CMP0..3`).

## Address decoder

For address `a` with bits `b0 b1 b2`:

```
VCC - p0(b0) - p1(b1) - p2(b2) - ROM.ADDR.a
```

where a bit of 1 uses a NO contact and a bit of 0 uses an NC contact; one
opposite-polarity contact per bit pulls the row to GND otherwise. Exactly one
row is high for any PC in 0..6. PC value 7 selects no row; it is unreachable
because HALT freezes the PC at address 6. The decoder is contacts only -- no
extra relays.

## Instruction word and program layout

`FIELDS` = the 16 fields of `rom_direct_machine` (including
`BRANCH_ON_CARRY`) plus `BT0`, `BT1`, `BT2` = 19 bits. Every program uses the
same seven-address layout:

```
0  LDI_A    A = 0
1  LDI_C    C = init_c
2  ALU      A = A + operand        (or C = C + 1 on the INC row)
3  INC      C = C + 1
4  BRANCH   taken -> 2, else fall through to 5
5  OUT
6  HLT
```

The branch target `BT = 2` is stored in the ROM word, so the branch is a real
PC load, not a hard-wired ring edge. The five banks are MULTIPLY (`3*5`), SUM
(`1+2+3+4+5`), THIRD (`4*3`), EIGHT (`2+2+2+2`) and OVERFLOW (`10+10` with the
carry latch). OVERFLOW ends at `A=4, carry=1, C=2`.

## Two-phase timing

```
W (STEP = 0): A/C commit the shadow captured in the previous E;
              PCN latches next = TAKEN ? target : PC + 1.
E (STEP = 1): PC copies PCN, the decoder follows, the transparent
              shadow captures the adder sum of the new instruction;
              A/C LOAD is 0, so no register changes.
```

As in the ring machine, the first W after reset commits address 0 using the
shadow's reset value 0. Address 0 is `LDI_A`, whose committed value is 0, so
the pipeline starts consistently.

## Boot / configuration drivers

Python drives only configuration lines:

```
RESET          reset line (asserted, then released)
ROM.PRG.D0     program bank bit 0
ROM.PRG.D1     program bank bit 1
ROM.PRG.D2     program bank bit 2
ROM.PRG.LOAD   bank-register load pulse
```

`ROM.SEL0` / `ROM.SEL1` are never driven (the bank is relay-held), the clock
node is never driven (the analog clock relays are frozen by the solver), and no
register D input or LOAD line is ever driven. The test asserts this.

## Verification

`--test` checks:

* RESET from eight arbitrary injected latch states returns to PC=0, A=C=0;
* all five programs run with **no latch seeds** under the analog clock, and
  their `(PC, A, C)` traces equal the plain Python emulation exactly;
* final A/OUT match (and carry/C for OVERFLOW);
* the PC both incremented and loaded a branch target, and the decoder was
  one-hot in every phase of every run;
* the analog period and total time are the physical clock's.

Output:

```
RESET OK
PROGRAM 1 MATCH ... PROGRAM 5 MATCH
NO SEEDS
CLOCK SOURCE ANALOG
DIRECT DATAPATH
PC COUNTER
ADDRESS DECODER
ROM PC OK
PERIOD 5.2887 ms
ROM SIZE 7x19x5
ROM CELLS 665
TOTAL RELAYS 845
```

## Simplifications (all documented, none faked)

* The PC uses a master register (PCN) so the load is race free; that is two
  3-bit D-latch banks, not one.
* The branch is a loop-back branch (`taken` while the condition is false),
  chosen so the seven-address layout works without an eighth address.
* Address 7 is not decoded to a ROM row; HALT guarantees the PC never reaches
  it.
* The clock is still the analog buzzer/edge model frozen per phase, and the
  program bank is still configuration loaded before boot -- both unchanged
  from `rom_direct_machine.py`.
