# ROM PC selector machine

`rom_pc_selector.py` is `rom_pc_machine.py` with the last Python-driven
configuration nodes removed. The program bank is no longer a relay register
loaded from the harness -- it is a **construction-time contact strap**.

`rom_pc_machine.py` still drove four nodes to pick a program bank:

```
ROM.PRG.D0  ROM.PRG.D1  ROM.PRG.D2  ROM.PRG.LOAD
```

None of them exists in this machine. The bank is selected by three jumpers
soldered when the machine is built, so each instance is physically wired for
exactly one program. During a run the only node Python ever drives is `RESET`.

```
python relay/rom_pc_selector.py --test
python relay/rom_pc_selector.py --run 1
python relay/rom_pc_selector.py --run 2
python relay/rom_pc_selector.py --run 3
python relay/rom_pc_selector.py --run 4
python relay/rom_pc_selector.py --run 5
```

## The strap

Three relays `RD.PRG.STRAP0..2` hold the three bank bits. A bit is a jumper on
the relay coil terminal:

| bank bit | coil wiring | relay | meaning |
| --- | --- | --- | --- |
| 1 | `VCC - GND` | energised | jumper to VCC |
| 0 | `GND - GND` | released | jumper to GND |

The relay's `NO`/`NC` contacts turn the held bit into the level
`ROM.PRG.Q{i}`, and the same contacts are what the ROM row-select chains read
(the old bank register's Q relays were read the same way):

```
ROM.PRG.Q{i} = STRAP{i} ? VCC : GND
```

Nothing can change the bank at runtime. `load_program()` is overridden to
raise, and the boot sequence is just `RESET` asserted and released. Changing
the program means re-soldering the strap -- rebuilding the machine -- which is
exactly what a construction-time selector is.

No switch contact is needed: a switch would be an external input, but the
strap is fixed wiring. There is no "coil driven by a switch" relay here
because there is no reason to make the selection changeable after assembly.

## What is inherited unchanged

Everything below the bank comes from `rom_pc_machine.py`:

* 3-bit relay **PC** (`PC.bit0..2`, reset-capable D latches) and 3-bit
  **PCN** master register holding the next address;
* contact-only **3-to-7 address decoder** driving the ROM row select;
* 19-bit **instruction word** (16 datapath bits plus `BT0..2` branch target);
* the direct two-phase E/W **datapath** (shadow register, carry latch, gated
  A/C loads, relay adder muxes);
* the **analog buzzer/edge clock** frozen per phase (never driven);
* the **no-seed RESET/start** chain;
* the five programs MULTIPLY (`3*5`), SUM (`1+2+3+4+5`), THIRD (`4*3`),
  EIGHT (`2+2+2+2`) and OVERFLOW (`10+10` with the carry latch).

## Verification

`--test` checks:

* `Circuit.drivers` is exactly `{RESET}` after boot -- no `ROM.PRG.*`, no
  `ROM.SEL0/1`, no clock node, no register D input or LOAD line;
* no `ROM.PRG` node is a driver at any time, and the strap coils are hard-wired
  to a rail (not driven);
* each strap relay holds its bank bit and `ROM.PRG.Q0..2` match it;
* at the active ROM address exactly the strapped bank's row select is high;
* all five programs run with **no latch seeds** under the analog clock, and
  their `(PC, A, C)` traces equal the plain Python emulation exactly;
* final A/OUT match (and carry/C for OVERFLOW);
* RESET from eight arbitrary injected latch states returns to PC=0, A=C=0;
* the PC both incremented and loaded a branch target, and the decoder was
  one-hot in every phase of every run;
* the analog period is the physical clock's.

Output:

```
PROGRAM 1 MATCH
PROGRAM 2 MATCH
PROGRAM 3 MATCH
PROGRAM 4 MATCH
PROGRAM 5 MATCH
NO SEEDS
RESET OK
BANK FROM CONTACTS
PC COUNTER
ADDRESS DECODER
DIRECT DATAPATH
CLOCK SOURCE ANALOG
PERIOD 5.2887 ms
TOTAL RELAYS 833
ROM PC SELECTOR OK
```

`--run N` prints the full `(PC, A, C)` trace and ends with the program's
result, e.g. `MULTIPLY 3 * 5 = 15`, `THIRD 4 * 3 = 12`,
`OVERFLOW 10+10 overflow = 4 (carry=1, C=2)`.

## Relay count

| machine | relays |
| --- | --- |
| `rom_pc_machine.py` (bank register: 3 D latches = 15 relays) | 845 |
| `rom_pc_selector.py` (3 strap relays) | 833 |

The 12-relay difference is the removed bank register: each `d_latch` is five
relays (D, EN, S, R, K), replaced by one strap relay per bit.

## Simplifications (documented, none faked)

* The strap is modelled as a relay coil tied directly to `VCC`/`GND`. That is
  an ideal jumper: no contact resistance, no pull-up. The relay really is
  energised or released by the wiring alone.
* `GND - GND` for a 0 bit is a coil with both terminals at ground (a jumper to
  ground); it draws no current and is never energised.
* The clock is still the analog buzzer/edge model frozen per phase, and the
  datapath/PC/decoder are inherited unchanged -- the only change in this
  module is how the bank is selected.
* Address 7 remains undecoded; HALT freezes the PC at 6.
