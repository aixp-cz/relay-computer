# Step-coupled relay clock

`coupled_step_clock.py` runs the analog buzzer and the ROM/PC relay machine
together: the buzzer ODE is integrated with dt = 1e-5 s and the machine is
re-solved at **every NC contact crossing**, with the load of the solved relay
state fed straight back into the buzzer supply.  There is no precomputed phase
schedule -- the E/W schedule of the machine and the buzzer period emerge from
the integration and the solves.

```
python relay/coupled_step_clock.py --test
python relay/coupled_step_clock.py --run 1     # ... 2 3 4 5
```

`--test` runs all five programs, prints the per-program periods, the baseline,
the aggregate delta and a per-step table, and exits 0 only if every check
passes.  `--run N` prints the period-by-period trace of program N and ends
with its result.

## The model

The buzzer is the physical relay of `analog_clock.Params`:

```
NC contact closed:   L di/dt = V - R i
NC contact open:     L di/dt = - R i
armature:            m x'' + b x' + k x = c i^2
```

with the same contact hysteresis (opens at `x_open`, closes at `x_close`) and
the same semi-implicit Euler step as `analog_clock.simulate`.

The machine shares the supply.  While the NC contact is closed, the terminal
voltage is the loaded divider of `coupled_clock.loaded_voltage`:

```
V = (V0 - Rs i) / (1 + Rs n / Rcoil)
```

where `n` is the number of energized machine relay coils in the current solved
state, excluding `RC.buzz.K` (that relay is the buzzer coil itself, already
represented by `i`).  `Rs = 5 ohm`, `Rcoil = 1500 ohm`, `V0 = 12 V`.

## The coupling loop

1. The machine is reset with no seed (`RomPcSelectorMachine.reset()`).
2. The buzzer is integrated one dt at a time with the current load `n`.
3. At an **NC opening** the machine is solved for phase E
   (`_settle_step(True, False)`); at an **NC closing** for phase W
   (`_settle_step(True, True)`) -- exactly the two solves of
   `RomPcMachine._period`, split so the buzzer can be integrated between them.
4. After each solve, `n` is counted from `machine.result.states` and used for
   the next interval.  One machine period is one full E/W cycle.

## What is exact and what is not

* **Exact:** the machine model is the unmodified `RomPcSelectorMachine`; the
  buzzer uses the unmodified `Params` and step; `n` is read from the real solved
  relay state, not estimated; the period is the interpolated NC-opening-to-NC-
  opening time of the actual integration.
* **The load is applied at the crossing**: the load is constant between two
  crossings and the crossing time is linearly interpolated, so the step change
  of `n` is first order in dt (dt = 1e-5 s).
* **The open phase does not see `n`**: while the NC contact is open the buzzer
  coil is disconnected from the supply and freewheels through its own
  resistance, so `n` cannot enter the buzzer equation there (it still changes
  the machine's supply).  `n` at E is nevertheless measured and reported.
* **Clock warm-up:** from rest the buzzer is transient (4.99, 5.22, 5.27,
  5.28 ms ...).  As in `coupled_clock.WARMUP_OPENINGS`, the clock alone runs for
  ten NC openings before the machine is clocked, so the reported periods are
  the coupled limit cycle, not the pull-in transient.  The machine is held in
  reset (never clocked) during the warm-up; from then on every crossing solves
  it.
* **One-way state coupling:** the relay machine is clocked sequentially, so its
  state sequence does not depend on the durations.  The coupling is therefore
  in the timing (the buzzer period depends on the machine load); the trace is
  unchanged, and that is verified, not assumed.

## Verified results

All five programs match the plain Python emulation of `rom_pc_machine.emulate`
in final A, final carry (program 5), and the full `(PC, A, C)` trace; there are
no latch seeds, reset from eight injected states returns to PC=0/A=C=0, and the
datapath/clock nodes are never driven from Python (only `RESET` is a driver).

Measured with `Rs = 5 ohm`, `Rcoil = 1500 ohm`:

```
PERIOD PROGRAM 1 5.3369 ms
PERIOD PROGRAM 2 5.3369 ms
PERIOD PROGRAM 3 5.3310 ms
PERIOD PROGRAM 4 5.3312 ms
PERIOD PROGRAM 5 5.3315 ms
BASELINE 5.2887 ms
DELTA +0.8559 percent
```

Per-step coupling, program 1 (the period really varies with the live load):

```
  period   n at W   n at E   period (ms)   vs previous
       2       73       59      5.46051   +0.13764 ms
       3       58       47      5.30953   -0.15098 ms
       4       37       71      5.23927   -0.07026 ms
       5       77       62      5.47258   +0.23331 ms
       6       60       47      5.31314   -0.15945 ms
       7       37       75      5.23332   -0.07981 ms
       8       77       67      5.47285   +0.23952 ms
       9       69       48      5.34283   -0.13002 ms
  spread over 19 periods: 5.21165 .. 5.53922 ms
```

The control run with `Rs = 0` (the load cannot reach the buzzer) gives
`5.29000 ms` with a spread of `0.000003 ms`: the same program, the same solver,
and the period no longer varies.  The step-to-step variation above therefore
comes from the coupling, not from the integration.

## Files

* `relay/coupled_step_clock.py` -- the implementation and all checks.
* this README.

Only the Python standard library is used.
