# Continuous-load coupled relay clock

`coupled_continuous.py` removes the last two coupling simplifications of
`coupled_step_clock.py`:

1. the machine load is no longer a **step** applied at each NC crossing, and
2. the buzzer is no longer **warmed up** before the machine is clocked.

It still drives the real relay machine: the machine is solved at every NC
crossing (`_phase_w` at a closing, `_phase_e` at an opening) and the resulting
relay state is fed back into the buzzer supply.

Only the Python standard library is used. Run from the repository root:

```
python relay/coupled_continuous.py --test
python relay/coupled_continuous.py --run 1     # 1..5
```

## Model

The buzzer is the physical relay of `analog_clock.Params`; the machine draws an
aggregate load current `i_m` from the same supply:

```
shared supply:   V = V0 - Rs * (i + i_m)
buzzer coil:     NC closed:  L di/dt = V - R i
                 NC open:    L di/dt = - R i
armature:        m x'' + b x' + k x = c i^2
machine load:    tau_m di_m/dt = n * V / Rcoil - i_m
```

`n` is the number of energized machine relay coils (`RC.buzz.K` excluded --
that relay *is* the buzzer coil already represented by `i`, exactly as
`coupled_step_clock.energized_load` counts it). Because `i_m` is an integrated
state, the supply voltage `V = V0 - Rs (i + i_m)` and the load current vary at
**every** integration step, not only when `n` changes.

## Why `tau_m = L_coil / R_coil`

A relay coil is an RL circuit, `L di/dt = V - R i`, whose current approaches
`V/R` exponentially with time constant `L/R`. The aggregate machine load is the
same kind of coil, so its lag is `tau_m = L_coil / Rcoil`. The machine relays
are the same relay type as the buzzer, so `L_coil = Params().L = 0.1 H`; with
`Rcoil = 1500 ohm`:

```
tau_m = 0.1 / 1500 = 6.667e-5 s = 66.67 us
```

That is short compared with a period (~5.3 ms) but long compared with the
integration step (5-20 us), so the lag is resolved and matters mostly for a few
hundred microseconds after each state change. `TAU_M` in the module is this
value; `integrate_continuous(..., tau_m=...)` accepts another.

## No warm-up

The machine starts in its **reset state** -- every memory relay released, NC
contact closed, `i = x = v = i_m = 0` -- and clocking starts immediately:
`_phase_w` runs at `t = 0` and the first NC opening ends period 0. No warm-up
openings are run and none are discarded. `run_continuous` asserts that the
machine is at `PC = 0`, `A = C = 0` when clocking starts.

Consequence, reported honestly: the mean period includes the pull-in
transient. For program 1 the first period is 1.8597 ms, the second 5.0459 ms,
and the limit cycle is ~5.2-5.5 ms, so the mean over the run (5.1370 ms) is
*below* the warmed-up limit cycle (~5.34 ms).

## Integration

RK4 on the state `(i, x, v, i_m)` with the contact state and `n` held over a
segment; the crossing instant is located with a cubic Hermite interpolation of
`x(t)` (endpoint positions and velocities), and after the crossing the
remainder of the step is integrated in the new contact state and with the new
load. This is the same event scheme as
`coupled_convergence.integrate_refined`, extended with the `i_m` state.

## Remaining simplifications (honest list)

- `n` is still piecewise constant between crossings: the machine is only
  solved at NC crossings, so its relay state cannot change in between. What is
  now continuous is the **load current** `i_m`, not `n`.
- The buzzer current is included in the supply drop in both contact states
  (`V = V0 - Rs (i + i_m)`). Physically, while the NC contact is open the buzzer
  coil freewheels through its own resistance and does not load the supply; the
  single stated formula is kept for simplicity.
- The machine is a logical relay network solved at each crossing; no
  coil-level dynamics are modelled on the machine side beyond the aggregate
  `i_m`.
- Contact hysteresis and the armature model are unchanged from
  `analog_clock.py`.

## Verified results

`python relay/coupled_continuous.py --test` (V0 = 12 V, Rs = 5 ohm,
Rcoil = 1500 ohm, tau_m = 66.67 us):

```
CONTINUOUS COUPLING OK
PROGRAM 1 MATCH ... PROGRAM 5 MATCH
NO SEEDS
NO WARMUP
RESET OK
DIRECT DATAPATH
PERIOD PROGRAM 1 5.1370 ms
PERIOD PROGRAM 2 5.1378 ms
PERIOD PROGRAM 3 5.0391 ms
PERIOD PROGRAM 4 5.0949 ms
PERIOD PROGRAM 5 4.9510 ms
BASELINE 5.2887 ms
DELTA -3.7998 percent
```

All five traces equal the plain Python emulation (`rom_pc_machine.emulate`),
with no latch seeds, reset from eight injected states OK, and only `RESET`
driven from Python (the datapath and clock are relay-wired).

`python relay/coupled_convergence.py --test` additionally runs the continuous
model at `dt = 1e-5` and `5e-6` s:

```
PROGRAM 1  scheme continuous
  1.0e-05 | mean 5.137011 ms | spread 3.679150 ms | max |diff| 0.000e+00 | 0.000000 %
  5.0e-06 | mean 5.137011 ms | spread 3.679150 ms | max |diff| 5.455e-10 | 0.000000 %
ORDER p (continuous) = 4.01
CONVERGENCE OK
DT INDEPENDENT
```

(The large spread is the included first period, 1.86 ms; the per-period
differences between the two step sizes are ~5e-10 ms, i.e. rounding level.)

## Output of `--run`

`--run N` prints one line per machine period with the committed `PC`, `A`, `C`,
the load `n` in the closed/open halves, the load current at the opening, and the
period, then the mean period and the program's result, e.g.
`MULTIPLY 3 * 5 = 15`.
