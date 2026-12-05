# ROM analog machine

`rom_analog_machine.py` runs the real-ROM relay machine from
`rom_machine.py` under the analog relay clock of `analog_clock.py` /
`analog_reset_computer.py` / `unified_analog_machine.py`, booting with the
no-seed RESET/start chain, and verifies all three programs against the plain
Python emulation in `rom_machine.emulate`.

Run from the repository root:

```
python relay/rom_analog_machine.py --test
python relay/rom_analog_machine.py --run 1
python relay/rom_analog_machine.py --run 2
python relay/rom_analog_machine.py --run 3
```

Standard library only.

## What is relay logic

* The ring (LDI_A -> LDI_C -> ALU -> INC -> BRANCH -> (ALU | OUT) -> HLT),
  7 addresses x 15 word bits x 3 banks = 315 ROM cells, the P0/P1 bank
  select, the compare constant, the ALU operand mux, the A/C registers and
  the relay adder -- all inherited unchanged from `RomMachine`.
* The RESET line: one relay whose NC contact sits in the coil supply of
  every K/M and A/C latch.  Asserting RESET clears every latch; releasing it
  lets the start chain set the LDI_A token.  No latch is seeded anywhere.
* The clock edge detector: `VCC - buzz.K.NO - mid - edge.E.NC - STEP`, with
  `STEP - edge.E.NO - GND` and `STEP - buzz.K.NC - GND`, so
  `STEP = buzz.K and not edge.E`.  `buzz.K` and `edge.E` are frozen at the
  phase the analog clock gives them, so the STEP level is physically
  determined and is never driven from Python.

## What remains Python-driven / modelled separately

These are the same documented simplifications the earlier machines use, not
new ones:

1. **Datapath routing.**  `RomMachine._execute` reads the settled control
   levels and drives the register D inputs / LOAD lines and the adder A
   input from Python.  The registers and the adder are relay circuits; only
   the wiring between the settled control lines and those circuits is
   routed in Python.
2. **Clock/machine back-reaction.**  The analog buzzer is integrated on its
   own (it is not electrically loaded by the machine).  The machine is
   solved at the two phase instants of each period (E: STEP = 1; W:
   STEP = 0), one analog period per machine period.
3. **Frozen clock relays.**  `solve_frozen` keeps `RC.buzz.K` and
   `RC.edge.E` at the analog phase while the rest of the circuit is solved
   to a fixed point.
4. **Period supply.**  The analog period lengths come from
   `analog_computer.measured_periods` (interpolated NC-opening crossing
   times of the settled limit cycle at dt = 1e-5 s).  The solver itself is
   the repository's fixed-point contact solver.

## Relay count

`RomMachine`'s step relay is named `ROM.CLK` and the analog clock adds two
relays (`RC.buzz.K`, `RC.edge.E`) on top of the base machine, so the circuit
has **459 relays**: the 457 of the real-ROM machine plus the 2 clock relays.

## Verified results

`--test` (R = 100 ohm, the default `Params`):

```
RESET OK
PROGRAM 1 MATCH
PROGRAM 2 MATCH
PROGRAM 3 MATCH
NO SEEDS
CLOCK SOURCE ANALOG
ROM ANALOG OK
PERIOD 5.2887 ms
PROGRAM 1 PERIODS 19
PROGRAM 1 TIME 100.5100 ms
PROGRAM 2 PERIODS 19
PROGRAM 2 TIME 100.5100 ms
PROGRAM 3 PERIODS 13
PROGRAM 3 TIME 68.7700 ms
TOTAL RELAYS 459
```

Final registers / output (each equals the Python emulation):

| Program | Expression | Final A | Final C | OUT | Periods | Total time |
|---------|------------|---------|---------|-----|---------|------------|
| 1 | 3 * 5   | 15 | 5 | 15 | 19 | 100.5100 ms |
| 2 | 1+2+3+4+5 | 15 | 6 | 15 | 19 | 100.5100 ms |
| 3 | 4 * 3   | 12 | 3 | 12 | 13 | 68.7700 ms |

For each program the whole `(state, A, C)` trace equals
`rom_machine.emulate(program)` row for row, and
`total_time == sum(periods[:machine.periods])` exactly (the sum of the
interpolated analog periods actually consumed).

## Time depends on the physical clock (R sweep)

Same program (1), same instruction count (19 periods), only the coil
resistance changes:

```
R= 50.0 ohm  PERIOD   5.6702 ms  TOTAL TIME 107.7333 ms
R=100.0 ohm  PERIOD   5.2900 ms  TOTAL TIME 100.5100 ms
R=200.0 ohm  PERIOD   5.0900 ms  TOTAL TIME  96.7100 ms
```

The total time is monotone in R and R = 50 vs R = 200 differs by
11.0233 ms, so the run time really comes from the analog clock rather than
from a fixed tick count.
