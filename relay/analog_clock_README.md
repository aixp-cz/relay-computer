# Analog relay clock

`analog_clock.py` replaces the discrete-time buzzer of `clock.py` with a
continuous-time physical model of a single relay wired as

```
VCC -- K.NC -- K.coil -- GND
```

The NC contact is in series with the relay's own coil, so the circuit is a
relaxation oscillator.  In `clock.py` the oscillation exists only because of
fixed `pull_in` / `drop_out` tick delays.  Here the period comes from the
electrical and mechanical dynamics.

Run from the repository root:

```
python relay/analog_clock.py --test
python relay/analog_clock.py --run
```

Only the Python standard library is used.

## Model

State: coil current `i`, armature displacement `x` (from its rest position),
armature velocity `v = dx/dt`, and the NC contact state `closed`.

### Electrical

```
contact closed:   L di/dt = V - R i
contact open:     L di/dt = - R i
```

The inductor current is continuous across contact transitions.  When the
contact opens there is no supply and the current decays through the coil
resistance.

### Mechanical

```
m x'' + b x' + k x = F - k x0,        F = c i^2
```

or, as a first-order system,

```
dx/dt = v
dv/dt = (c i^2 - b v - k (x - x0)) / m
```

`x0` is the spring rest position (set to 0).  The magnetic force is
proportional to `i^2`, which is always attractive (positive).

### Contact with hysteresis

```
NC closed while x <  x_open
NC opens  when  x >= x_open
NC closes when  x <= x_close        (x_close < x_open)
```

Hysteresis is what makes the switching robust: the contact cannot chatter at a
single threshold.

### Integration

Semi-implicit Euler with a fixed step `dt = 1e-5 s`:

```
i <- i + (di/dt) dt
v <- v + (dv/dt) dt
x <- x + v dt          (uses the updated velocity)
```

`dt` is small compared with the electrical time constant
`L/R = 1 ms` and the mechanical period `2*pi*sqrt(m/k) ~ 6.3 ms`.  Contact
crossing times are linearly interpolated between steps.  The period is measured
between successive open-to-closed transitions after discarding the first two
cycles as transient; the duty cycle is the fraction of that window during which
the NC contact is closed.

## Parameters

| symbol | value | unit |
| --- | --- | --- |
| `V` | 12 | V |
| `L` | 0.1 | H |
| `R` | 100 | ohm |
| `m` | 1e-4 | kg |
| `b` | 0.05 | N s/m |
| `k` | 100 | N/m |
| `c` | 5 | N/A^2 |
| `x_open` | 1.5e-4 | m |
| `x_close` | 8e-5 | m |
| `x0` | 0 | m |
| `dt` | 1e-5 | s |

These values were chosen so that all three resistances in the sweep
(50, 100, 200 ohm) still reach `x_open` and oscillate.  With the initial
`x_open = 4e-4 m` the 200 ohm case never opened the contact (steady current
`V/R` gives only `0.18 mm` of static travel), so `x_open` was lowered.

## Results

`--test` on the parameters above:

```
ANALOG CLOCK OK
PERIOD 5.2887 ms
DUTY 0.4303
CYCLES 16
RELAYS 1
EQUIV TICKS 5.2887
SWEEP OK
```

The 16 measured cycles have a period standard deviation of `0.0735 %`
(well under the 1 % bound), and the trajectory stays bounded
(peak `i = 0.108 A`, peak `x = 0.557 mm`).

### Parameter sweeps

The period is a genuine function of the physics, which the discrete model
(period fixed at `pull_in + drop_out = 5` ticks) cannot show.

```
R (ohm)   period (ms)   duty    jitter
50        5.6644        0.367   0.220%
100       5.2887        0.430   0.074%
200       5.0902        0.578   0.008%

k (N/m)   period (ms)   duty    jitter
50        6.6675        0.335   0.067%
100       5.2887        0.430   0.074%
200       4.0797        0.505   0.058%
```

Both sweeps are strictly monotone: a larger coil resistance lowers the current
and the magnetic force, while a stiffer spring raises the restoring force.
Both shorten the period in this parameter range.

### Comparison with `clock.py`

The discrete buzzer has a period of exactly 5 ticks by construction.  The
analog period is a physical time, `5.2887 ms`, i.e.

```
EQUIV TICKS 5.2887        (period / nominal 1 ms tick)
```

So the analog oscillator happens to land near the discrete model's 5-tick
period, but only the analog model explains *why* the period has that size, and
it moves when `R` or `k` changes.

## Simplifications

- Single-degree-of-freedom armature (`x` only).  No mechanical stops, so `x`
  can go slightly negative during the underdamped overshoot; a real armature
  would hit a backstop.
- Magnetic force is the smooth law `c i^2`: no saturation, no eddy currents,
  no position dependence of the force.
- Ideal RL coil.  When the contact opens the current freewheels through `R`
  only: no flyback diode, no arcing, no contact bounce.
- Instantaneous contact switching with hysteresis; no separate contact transit
  time beyond the armature motion.
- Deterministic, no noise.  `R` is constant (no coil heating) and the supply
  `V` is ideal and always on (`START` held closed).
- `x0 = 0`, and the mechanical parameters are lumped constants.
- Semi-implicit Euler is first order in `dt`.  The step is small enough that
  the reported period jitter is dominated by the limit cycle, not by
  integration error.

## Files

- `relay/analog_clock.py` - the model, `--test` and `--run`.
- `relay/analog_clock_README.md` - this document.
