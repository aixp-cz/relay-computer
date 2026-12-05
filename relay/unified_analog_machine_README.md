# Unified analog machine

`relay/unified_analog_machine.py` runs the **unified ROM machine**
(`unified_machine.py`) under the **analog relay clock**
(`analog_clock.py`, `analog_reset_computer.py`), boots it from the **no-seed
RESET** line, and verifies **both** programs end to end.

Run from the repository root:

```
python relay/unified_analog_machine.py --test
python relay/unified_analog_machine.py --run multiply
python relay/unified_analog_machine.py --run sum
```

Only the Python standard library is used.

## What is reused, unchanged

* Shared ring and relay ROM from `unified_machine.py`:
  `LDI_A -> LDI_C -> ALU -> INC -> BRANCH -> (ALU | OUT) -> HLT`, with the
  program-select relay `P` (`P_SEL = 1` -> MULTIPLY, `P_SEL = 0` -> SUM)
  selecting the ALU operand and the compare constant through contacts.
* No-seed RESET + start chain from `unified_machine.py` / `reset_machine.py`:
  the RESET relay's NC contact sits in every latch coil supply, and on
  release the empty ring sets the `LDI_A` token.
* Analog clock from `analog_clock.py` / `analog_reset_computer.py`: RL coil,
  spring-loaded armature, hysteretic NC contact, integrated with
  `dt = 1e-5 s`. The interpolated NC-opening crossing time is the STEP
  event; one analog period is one machine period, phase E (STEP = 1) then
  phase W (STEP = 0). The STEP level comes from a frozen buzzer/edge contact
  pair, never from Python.

`UnifiedAnalogMachine` subclasses `UnifiedMachine`, adds the two clock
relays (`RC.buzz.K`, `RC.edge.E`, sharing coil `RC.K`) and overrides
`settle()` to solve with those two relays frozen at the current phase.

## Verified output

`--test` prints (values from a default-parameter run):

```
RESET OK
MULTIPLY MATCH
SUM MATCH
NO SEEDS
CLOCK SOURCE ANALOG
UNIFIED ANALOG OK
PERIOD 5.2887 ms
MULTIPLY PERIODS 19
MULTIPLY TIME 100.5113 ms
SUM PERIODS 19
SUM TIME 100.5113 ms
TOTAL RELAYS 134
```

The `PERIOD` line is `analog_clock.analyze(Params()).period`. The per-run mean
(19 periods) is 5.2901 ms, within 2 % of it.

### What each line proves

* `RESET OK` -- 8 arbitrary injected latch states are forced to 0 by RESET and
  the ring restarts in `LDI_A` with `A = C = 0`.
* `MULTIPLY MATCH` / `SUM MATCH` -- for each program the machine is built with
  no driver and no solved state, reset with **no seed**, run under the analog
  clock to HLT, and the `(state, A, C)` trace equals `unified_machine.emulate`
  exactly. Final `A = 15` and `OUT = 15`.
* `NO SEEDS` -- `reset()` passes no latch seed anywhere.
* `CLOCK SOURCE ANALOG` -- `UNI.STEP` is not a Python driver; it is set by the
  frozen clock contacts.
* `UNIFIED ANALOG OK` -- both programs passed all of the above.
* `TOTAL RELAYS 134` -- 132 from the unified machine plus the 2 analog clock
  relays; both programs build the same circuit.

### `--run` traces

`--run multiply` prints one line per period and ends with `3 * 5 = 15`
(`A` counts 3, 6, 9, 12, 15 with `C` 1..5). `--run sum` ends with
`1+2+3+4+5 = 15` (`A` counts 1, 3, 6, 10, 15 with `C` 1..6). Both use 19
periods.

### Period count depends on R

Same program, same instruction sequence, only the physical clock's coil
resistance changes (MULTIPLY, 19 periods):

```
R= 50.0 ohm  PERIOD   5.6686 ms  TOTAL TIME 107.7033 ms
R=100.0 ohm  PERIOD   5.2901 ms  TOTAL TIME 100.5113 ms
R=200.0 ohm  PERIOD   5.0900 ms  TOTAL TIME  96.7099 ms
```

The total time is monotone in R; R=50 vs R=200 differs by 10.9934 ms.

## Simplifications (all inherited, none hidden)

1. **Clock and machine are solved separately.** The analog clock is not
   electrically loaded by the machine; the machine is solved at the two phase
   instants of each period. There is no back-reaction, exactly the documented
   fallback of `analog_computer.py`.
2. **Clock relays are frozen in the fixed-point solve.** The instantaneous
   relay solver has no delays, so `RC.buzz.K` and `RC.edge.E` take their state
   from the analog waveform (`clocked_counter.solve_frozen`). Their contacts
   are still ordinary contacts in the circuit.
3. **Datapath routing is Python.** As in `unified_machine.py` and
   `reset_machine.py`, the register D inputs and LOAD lines are driven by
   Python from the relay-decoded control lines. The adder, the A/C registers,
   the ring, the ROM, the compare and the reset/start logic are relay
   circuits.
4. **Period supply is a measured list.** `measured_periods` returns the
   interpolated NC-opening periods of the settled limit cycle; each analog
   period is one machine period. Total time is the exact sum of the consumed
   periods, and the mean is checked against `analyze()` within 2 % (the
   limit-cycle periods jitter slightly, so the total is not exactly
   `n * one period`).
5. **Warm start during execution.** After boot, each solve starts from the
   previous solved state (continuation of a held latch state). This is not a
   boot seed: the initial `reset()` starts from the all-released circuit.
