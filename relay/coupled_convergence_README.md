# Coupled per-step clock convergence test

`coupled_convergence.py` checks whether the per-step coupled clock of
`coupled_step_clock.py` gives periods that depend on the integration step
`dt`. It runs the same coupled simulation at `dt = 1e-5 s` and `dt = 5e-6 s`,
compares mean period, every period and the spread, and -- if the difference is
above 0.1 % -- refines the integration until it is not.

Only the Python standard library is used.

```
python relay/coupled_convergence.py --test
```

Exit code 0 means the periods are `DT INDEPENDENT`.

## Coupled model (unchanged)

The buzzer ODE of `analog_clock.Params` and the machine solve at every NC
crossing are the ones of `coupled_step_clock.py`:

```
NC closed:  L di/dt = V - R i,   V = (V0 - Rs i) / (1 + Rs n / Rcoil)
NC open:    L di/dt = - R i
armature:   m x'' + b x' + k x = c i^2
```

`n` is the number of energized machine relay coils (minus `RC.buzz.K`) read
from `machine.result.states` after each phase solve, and it is fed straight
back into the buzzer supply. The machine is solved at every opening (phase E)
and closing (phase W), exactly as in `integrate_coupled`.

## Two schemes

### `euler` -- the baseline

This is exactly `coupled_step_clock.integrate_coupled`:

* semi-implicit Euler for `(i, x, v)`;
* the crossing fraction is linear in `x` between the two step endpoints;
* the load `n` is held over the whole step and the new value is applied on the
  **next** step, i.e. the load step is one `dt` late.

### `refined` -- what was changed

The machine-side coupling is reused unchanged (`_phase_w`, `_phase_e`,
`energized_load`), but three numerical parts were replaced:

1. **RK4 instead of semi-implicit Euler** for the electrical/mechanical state
   `(i, x, v)` inside one contact state (`_rk4`).
2. **Cubic Hermite crossing.** The crossing fraction of `x_open` / `x_close`
   is located by interpolating `x(t)` from both endpoint positions *and*
   velocities (`dx/dt = v`) and bracketing the threshold by bisection
   (`_hermite_cross_fraction`). The state is then integrated *to* the crossing
   with RK4, instead of taking a whole Euler step across it.
3. **Load and contact switched exactly at the crossing.** At the crossing the
   machine phase is solved (as before), `n` is updated, and the remainder of
   the step is integrated in the new contact state and with the new load.
   The load is no longer one step late.

## Results

`Rcoil = 1500 ohm`, `Rs = 5 ohm`, 10 warm-up openings, programs 1 and 2.

### Baseline (`euler`)

```
PROGRAM 1
  dt       mean period   spread      max |diff| vs 1e-5   rel diff
  1.0e-05  5.336871 ms   0.327569 ms  0                    0
  5.0e-06  5.337675 ms   0.324786 ms  5.468e-03 ms         0.102440 %

PROGRAM 2
  1.0e-05  5.336865 ms   0.319760 ms  0                    0
  5.0e-06  5.337655 ms   0.316393 ms  8.785e-03 ms         0.164589 %
```

The largest per-period difference is above the 0.1 % tolerance (program 2:
0.1646 %), so the baseline is **not** `DT INDEPENDENT`.

### Refined

```
PROGRAM 1
  dt       mean period   spread      max |diff| vs 1e-5   rel diff
  1.0e-05  5.338314 ms   0.326787 ms  0                    0
  5.0e-06  5.338314 ms   0.326787 ms  5.446e-10 ms         ~0 %

PROGRAM 2
  1.0e-05  5.338921 ms   0.316771 ms  0                    0
  5.0e-06  5.338921 ms   0.316771 ms  5.406e-10 ms         ~0 %
```

Every period differs by about `5e-16 s` (`~5e-7 us`), which is at the level of
double-precision roundoff accumulated over 19 periods. The spread is identical
at both step sizes.

Note that the refined mean (`5.338314 ms`) differs from the Euler mean
(`5.336871 ms`) by `1.4e-3 ms` (`0.027 %`): the Euler value carries a
first-order error, the RK4 value is the converged one.

### Measured order of convergence

Using a third level `dt = 2e-5 s` and the RMS of the per-period differences:

```
p = log2( rms(T(2e-5) - T(1e-5)) / rms(T(1e-5) - T(5e-6)) ) = 4.01
```

which is the expected fourth order of RK4 (`ORDER p = 4.01`).

### Program traces

Both programs are verified against `rom_pc_machine.emulate` at both `dt`
values and with both schemes (`TRACE PROGRAM n MATCH`). The `(PC, A, C)` rows
and the final `A` / `OUT` are unchanged by `dt`.

### Rs = 0 control

With `Rs = 0` no machine load reaches the buzzer, so the period must be flat
and independent of `dt`:

```
dt=1.0e-05  period 5.293996 ms  spread 7.818e-06 ms
dt=5.0e-06  period 5.293996 ms  spread 7.818e-06 ms
dt=5e-6 vs dt=1e-5: 0.00000 %
```

`RS=0 FLAT`. The spread of `7.8e-6 ms` is a slow drift of the mechanical
amplitude, identical at both step sizes.

(The printed `[Euler analyze ...]` line is only a reference:
`analog_clock.analyze` uses semi-implicit Euler and its period carries a
first-order bias, so the control checks flatness and the `dt` difference, not
agreement with that biased value.)

## Verdict

```
ORDER p = 4.01
CONVERGENCE OK
DT INDEPENDENT
```

The refined periods agree between `dt = 1e-5 s` and `dt = 5e-6 s` to
roundoff, far below the 0.1 % tolerance.
