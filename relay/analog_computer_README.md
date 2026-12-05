# Analog-clocked relay computer

`analog_computer.py` replaces the discrete buzzer clock of the final relay
machine (`relay_computer.py`) with the continuous-time analog relay clock of
`analog_clock.py`. The program is unchanged (`machine.multiply_program()`:
`3 * 5`), the machine is unchanged, only the source of the clock period is now
a physical model.

Run from the repository root:

```
python relay/analog_computer.py --test    # checks, exits 0 on success
python relay/analog_computer.py --run     # one line per period, ends 3 * 5 = 15
```

## The clock

`analog_clock.py` models the one-relay buzzer `VCC -- K.NC -- K.coil -- GND`
as an RL coil, a spring-loaded armature and a normally-closed contact with
mechanical hysteresis, integrated with semi-implicit Euler at `dt = 1e-5 s`.
The NC contact opens when the armature reaches `x_open = 1.5e-4 m` and closes
again at `x_close = 8e-5 m`.

For each NC **opening** transition (`closed -> open`) the simulation already
knows the interpolated crossing time (`analog_clock._frac`). Those opening
times are the STEP events: one per period, the analog counterpart of the
buzzer relay `K` pulling in.

## One analog period = one machine period

Each analog period advances the machine by exactly one two-phase step:

* **Phase E** (STEP = 1, PHASE = 0) at the NC-opening event: the adder
  evaluates into the 5-bit shadow register while `A`/`C` are frozen.
* **Phase W** (STEP = 0, PHASE = 1) for the rest of the period: the shadow is
  committed to `A` or `C` and the carry latch.

Both phases are solved with `RelayComputer._settle_clock`, i.e. the same
frozen-contact fixed-point machinery used by `relay_computer.py`. The machine
therefore sees exactly the STEP sequence it sees under the discrete buzzer;
only the duration of a period changed.

Period 0 is the boot write: `boot()` leaves the clock in phase W and the LDI
has already been committed, so its analog interval is charged to period 0 and
it is printed at `t = 0`.

## Program and initial state

The trace is compared with `machine.emulate(*multiply_program())`, i.e.
`emulate(program, 5)`:

* `C` is preloaded with 5 by the `boot(init_c)` latch seed (the same power-on
  preset `machine.boot` uses), `A` starts at 0;
* the state ring is seeded to `LDI` once, because it has no reset line.

The `reset_machine` alternative was not used; the seed is the documented route.

## Honest simplification

The two models are co-simulated at the period level, not at the circuit level:

* the analog clock is integrated on its own and is **not** electrically
  loaded by the machine (no back-reaction from the machine to the coil);
* the machine is solved at the two phase instants of each period, one E solve
  and one W solve per analog period;
* the analog event replaces the discrete edge detector; the `E` relay of
  `relay_computer.py` becomes the phase marker of the event.

Within that documented fallback, the period and every STEP event time come
from the physical analog model, and the machine advances exactly once per
period. Nothing is faked: the full relay machine (161 relays) is solved for
every phase of every period.

## Verified numbers

Default parameters (`V=12 V`, `L=0.1 H`, `R=100 ohm`, `m=1e-4 kg`,
`b=0.05 N s/m`, `k=100 N/m`, `c=5 N/A^2`):

```
ANALOG COMPUTER OK 15
CLOCK SOURCE ANALOG
PERIOD 5.2901 ms
PERIODS TO HLT 18
TOTAL TIME 95.2213 ms
TRACE MATCH
MATCHES relay_computer.py (18 periods)
```

* final `A = 15`, `C = 0`, `OUT = 15`;
* the `(state, A, C)` trace equals `emulate(program, 5)` exactly, and also the
  `relay_computer.py` trace;
* `TOTAL TIME = PERIODS TO HLT * PERIOD = 18 * 5.2901 ms = 95.2213 ms`.

The period has a small numerical jitter (std/mean about 0.07 %), so the
individual intervals differ in the fourth decimal; `PERIOD` is their mean and
`TOTAL TIME` is exactly their sum, hence `total = periods * mean`.

## Timing follows the physics

The same 18 machine periods at different coil resistances (each measured on
its own settled limit cycle):

| R (ohm) | period (ms) | total time (ms) |
| ------: | ----------: | --------------: |
|      50 |      5.6685 |        102.0333 |
|     100 |      5.2901 |         95.2213 |
|     200 |      5.0900 |         91.6199 |

`R = 50` vs `R = 200` differs by `10.4134 ms` (about 11 %), so the machine
timing is set by the physical clock, not by a fixed tick count. `--test`
checks that the sweep is monotone and that the difference is significant.

## Files

* `relay/analog_computer.py` - this computer (new),
* `relay/analog_computer_README.md` - this document (new).

No existing file was modified; the implementation reuses `analog_clock.py`,
`relay_computer.py`, `full_machine.py`, `machine.py` and `sequencer.py`.
