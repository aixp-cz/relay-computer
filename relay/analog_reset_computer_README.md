# Analog-clocked reset computer

`analog_reset_computer.py` merges two verified lines of this repository:

- **the reset line of `reset_machine.py`** -- one RESET relay whose NC contact
  is in the coil supply of every state and register latch, a start chain that
  sets the first state when RESET is released and the ring is empty, and a
  count-up program (`C` starts at 0, a contact chain detects `C == 5`);
- **the physical clock of `analog_clock.py` / `analog_computer.py`** -- an RL
  coil, a spring-loaded armature and a hysteretic normally-closed contact,
  integrated with `dt = 1e-5 s`.  The interpolated NC-opening time is the STEP
  event.

The result boots from RESET alone (no latch seed) and is clocked by the analog
relay model, yet still computes `3 * 5 = 15`.

## Run

From the repository root:

```
python relay/analog_reset_computer.py --test
python relay/analog_reset_computer.py --run
```

`--test` exits 0 and prints:

```
RESET OK
NO SEEDS
ANALOG RESET COMPUTER OK 15
CLOCK SOURCE ANALOG
TRACE MATCH
PERIOD 5.2901 ms
PERIODS TO HLT 18
TOTAL TIME 95.2213 ms

R sweep (same machine and periods, only the physical clock changes):
  R= 50.0 ohm  PERIOD   5.6685 ms  TOTAL TIME 102.0333 ms
  R=100.0 ohm  PERIOD   5.2901 ms  TOTAL TIME  95.2213 ms
  R=200.0 ohm  PERIOD   5.0900 ms  TOTAL TIME  91.6199 ms
  R=50 vs R=200: total time differs by 10.4134 ms
```

`--run` prints one line per period (crossing time, state, `A`, `C`) and ends
with `3 * 5 = 15`:

```
p00 t=   0.0000 ms  LDI  A= 0 C= 0
p01 t=   5.2911 ms  ADD  A= 3 C= 0
...
p17 t=  89.9313 ms  HLT  A=15 C= 5
3 * 5 = 15
```

## How the two parts are combined

`AnalogResetComputer` subclasses `ResetMachine`, so it inherits the whole
contact-level reset machine: the one-hot K/M ring, the A/C registers, the
`C == 5` compare, the start chain and the RESET relay in every latch supply.

It then adds the same clock edge detector that `RelayComputer` uses:

```
VCC - buzz.K.NO - mid - edge.E.NC - STEP      (STEP = K and not E)
STEP - edge.E.NO - GND,   STEP - buzz.K.NC - GND
```

`buzz.K` and `edge.E` are *frozen* in the fixed-point solve (via
`clocked_counter.solve_frozen`) at the state the analog clock gives them for
the current phase.  `RM.STEP` is therefore a relay node, not a Python driver.

One analog period is one instruction period, split exactly like
`analog_computer.py`:

- **phase E** (`K = 1, E = 0`, the NC opening): `STEP = 1`; the slave bank
  copies master to slave and the ring token moves;
- **phase W** (`K = 1, E = 1`): `STEP = 0`; the master bank loads the next
  state from the combinational next-state relays (including `C == 5`).

The period and the STEP event times come from `analog_clock.simulate`
(`measured_periods`, the last openings of the settled limit cycle).

## Boot with no seeds

`AnalogResetComputer()` builds relays only: `Circuit.drivers` is empty and
`result is None`.  `reset()` asserts RESET high with **no seed**, checks that
every memory relay dropped, releases RESET, and lets the start chain set the
LDI token.  The first state is deterministic: `LDI`, `A = 0`, `C = 0`.
`--test` asserts that the clock node is never in `Circuit.drivers`, and the
reset check is repeated from eight arbitrary injected latch states.

## Verification

- `RESET OK` -- eight injected arbitrary latch states all return to the
  known start state.
- `NO SEEDS` -- construction drives nothing and solves nothing; reset passes
  no seed; the clock node is not a driver.
- `ANALOG RESET COMPUTER OK 15` -- the run reaches `A = 15`, `OUT = 15`.
- `TRACE MATCH` -- the `(state, A, C)` trace equals the plain-Python
  emulation of the count-up program (`reset_machine.emulate`), all 18 rows.
- Timing -- `total time = sum of the first 18 analog periods`, and the mean
  period agrees with `analog_clock.analyze()` within 2 %.
- R sweep -- the same 18 periods at `R = 50 / 100 / 200 ohm` give
  `102.0333 / 95.2213 / 91.6199 ms`, so the physical clock still drives the
  machine.

## Simplifications (honest fallback)

These are the same documented simplifications as the parent modules; nothing
is faked.

1. **No back-reaction.**  The analog clock is integrated on its own (not
   electrically loaded by the machine).  The machine is solved at the two
   phase instants of each period; the clock supplies period and event times.
2. **Datapath routing is Python.**  As in `reset_machine.py`, register D
   inputs and LOAD lines are driven by Python during `_execute`.  The clock,
   the ring, the reset line and the `C == 5` compare are relay logic.  The
   adder and registers themselves are relay circuits.
3. **Two phase instants, not a continuous relay trajectory.**  Each period is
   solved at E and W, exactly as `analog_computer.py` does.  The clock relays
   are frozen at those instants rather than integrated together with the
   machine.
4. **The analog clock waveform is a limit cycle.**  Periods are taken from
   the last openings after the start-up transient, not from the first
   period.
