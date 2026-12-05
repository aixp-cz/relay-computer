# Per-coil coupled relay clock

`coupled_coils.py` replaces the aggregate machine-load current `i_m` of
`coupled_continuous.py` with **one RL element per energized machine relay
coil**. Each coil has its own current state, every current is summed into the
supply drop, and identical coils are grouped into **cohorts** so the cost stays
small. The machine is still the real relay machine: it is solved at every NC
crossing (`_phase_w` at a closing, `_phase_e` at an opening) and its energized
coil set is fed back into the buzzer supply.

Only the Python standard library is used. Run from the repository root:

```
python relay/coupled_coils.py --test
python relay/coupled_coils.py --run 1     # 1..5
```

## Model

The buzzer is the physical relay of `analog_clock.Params`; every machine relay
coil is an RL element on the same supply:

```
shared supply:   V = V0 - Rs * (i_buzzer + sum of all coil currents)
buzzer coil:     NC closed:  L di/dt = V - R i
                 NC open:    L di/dt = - R i
machine coil:    energized:  L di/dt = V - Rcoil i
                 released:   L di/dt = - Rcoil i      (freewheeling)
armature:        m x'' + b x' + k x = c i^2
```

`RC.buzz.K` is the buzzer coil itself (its current is `i`), so it is not
counted among the machine coils -- exactly as
`coupled_step_clock.energized_load` counts. `TAU_COIL = L / Rcoil = 66.67 us`.

## Cohorts: exact for identical coils

All coils are identical (`L = 0.1 H`, `Rcoil = 1500 ohm`) and every energized
coil sees the same terminal voltage `V`, so their ODEs are identical: coils
with the same current stay identical for ever and one state represents the
whole group. A cohort is `[count, current, names]`; a cohort of `k` coils
contributes `k * current` to the supply load.

Two reductions are used:

- **Freewheeling coils.** A released coil obeys `L di/dt = -Rcoil i`, which
  does not depend on `V` and is linear. The sum of any number of such currents
  obeys the same equation, so all freewheeling currents are merged into one
  decaying state. This is exact for the sum, the only quantity that enters the
  supply drop.
- **Energized cohorts.** Energized cohorts share the same ODE, so their
  currents converge exponentially (time constant `L/Rcoil`). Cohorts whose
  currents differ by less than `MERGE_EPS = 1e-12 A` are merged; the merged
  current is the count-weighted mean, so the total current is preserved
  exactly. The merge error per switched-off coil is at most `MERGE_EPS`.

In practice the model needs at most **2 cohorts** per period (see the table):
one bulk cohort and the cohort created at the last crossing.

## Switching policy (documented)

At a crossing the energized set is read from the solved machine state:

- a relay that **de-energizes** keeps its own current and freewheels;
- a relay that **re-energizes** starts from `0` -- its residual freewheeling
  current is discarded.

The same policy is used by the brute-force check, so the two agree by
construction. Discarding the residual current is the one physical
simplification of the coil model; it matters only if a relay re-closes within a
few `L/Rcoil` (~67 us) of releasing.

## Integration

RK4 on `(i, x, v, cohort currents..., freewheeling current)` with the contact
state and the coil set held over a segment. The crossing instant is located
with the same cubic Hermite interpolation of `x(t)` as
`coupled_continuous.integrate_continuous`, and after the crossing the
remainder of the step is integrated with the new contact state and coil set.

## Verification

`--test` runs all five programs and additionally:

- compares the cohort model against a **brute-force per-coil** simulation for
  one period (every energized coil its own cohort, every freewheeling current
  kept separately) and prints `COHORT EXACT` when they agree within `1e-6`
  relative (measured: **0.000e+00** over 42 coils);
- checks the reset from eight injected latch states, the absence of seeds and
  warm-up, and that only `RESET` is driven from Python.

`coupled_convergence.py --test` runs the same per-coil model at
`dt = 1e-5` and `5e-6` s (scheme `coils`), prints its dt table and the measured
order, and still ends with `CONVERGENCE OK` / `DT INDEPENDENT`.

## Verified results

`python relay/coupled_coils.py --test` (V0 = 12 V, Rs = 5 ohm,
Rcoil = 1500 ohm):

```
PER-COIL COUPLING OK
PROGRAM 1 MATCH ... PROGRAM 5 MATCH
NO SEEDS
NO WARMUP
RESET OK
DIRECT DATAPATH
COHORT EXACT
PERIOD PROGRAM 1 5.1370 ms
PERIOD PROGRAM 2 5.1378 ms
PERIOD PROGRAM 3 5.0391 ms
PERIOD PROGRAM 4 5.0949 ms
PERIOD PROGRAM 5 4.9510 ms
BASELINE 5.2887 ms
DELTA -3.7998 percent
COHORT CHECK program 1: rel error 0.000e+00 over 42 coils (tolerance 1e-06)
```

The periods coincide with `coupled_continuous` to the printed digit: the sum
of the per-coil currents obeys exactly the aggregate RL equation, so the
per-coil split refines the *bookkeeping* of the load, not its total. The mean
includes the pull-in transient (first period 1.86 ms), which is why it is below
the warmed-up limit cycle.

`python relay/coupled_convergence.py --test`, scheme `coils`:

```
PROGRAM 1  scheme coils
  1.0e-05 | mean 5.137011 ms | spread 3.679150 ms | max |diff| 0.000e+00 | 0.000000 %
  5.0e-06 | mean 5.137011 ms | spread 3.679150 ms | max |diff| 5.455e-10 | 0.000000 %
ORDER p (coils) = 4.01
CONVERGENCE OK
DT INDEPENDENT
```

## Remaining simplifications (honest list)

- The machine relay state is still piecewise constant between crossings: the
  machine is only solved at NC crossings.
- Freewheeling coil current is included in the supply drop
  (`V = V0 - Rs (i + sum of all coil currents)`), as stated for this model.
  Physically a freewheeling coil is not across the supply; the decaying term is
  small and short-lived.
- A re-energized coil starts from zero (residual current discarded).
- Contact hysteresis and the armature model are unchanged from
  `analog_clock.py`.

## Output of `--run`

`--run N` prints one line per machine period with the committed `PC`, `A`, `C`,
the coil count in the closed/open halves, the maximum number of cohorts, the
total coil current at the opening, and the period, then the mean period and
the program's result, e.g. `MULTIPLY 3 * 5 = 15`.
