# Coupled relay clock

`coupled_clock.py` closes the loop that `analog_computer.py` leaves open: the
relay buzzer and the relay machine share **one** supply, so the coils the
machine energizes pull the buzzer's terminal voltage down and change its
period. The machine is the stored-program relay computer of
`rom_pc_selector.py` (relay PC, 3-to-7 decoder, direct E/W datapath, strapped
program bank); the clock is the physical relay oscillator of
`analog_clock.py`.

Only the Python standard library is used.

```
python relay/coupled_clock.py --test
python relay/coupled_clock.py --run 1
python relay/coupled_clock.py --run 2
python relay/coupled_clock.py --run 3
python relay/coupled_clock.py --run 4
python relay/coupled_clock.py --run 5
```

## Model

All values are SI. The buzzer parameters are `analog_clock.Params`:
`V0 = 12 V`, `L = 0.1 H`, `R = 100 ohm`, `m = 1e-4 kg`, `b = 0.05 N s/m`,
`k = 100 N/m`, `c = 5 N/A^2`, `x_open = 1.5e-4 m`, `x_close = 8e-5 m`,
integrated with `dt = 1e-5 s` by semi-implicit Euler, exactly as
`analog_clock.simulate`.

### Shared supply

A source `V0` behind a series resistance `Rs`. The buzzer coil draws `i`; `n`
energized machine relay coils of resistance `Rcoil` draw `n V / Rcoil` each.
Kirchhoff at the supply node:

```
V = V0 - Rs * (i + n * V / Rcoil)
  = (V0 - Rs * i) / (1 + Rs * n / Rcoil)
```

So `V = V0` when `Rs = 0` (the uncoupled clock, by construction, not by a
special case in the code) and `V` sags as `n` grows.

### Buzzer

```
NC contact closed:   L di/dt = V - R i
NC contact open:     L di/dt = - R i
armature:            m x'' + b x' + k x = c i^2
```

The NC contact opens at `x_open` and closes at `x_close` (mechanical
hysteresis), with the crossing time interpolated between integration steps.

### Machine loading

`n` is read from the solved machine state (`result.states`) after every phase
solve. `RC.buzz.K` is **excluded**: that relay is the buzzer coil already
represented by `i`. Every other energized coil counts, clock-side relays
(`RC.edge.E`, `RC.PHASE.K`) included.

One analog period is one machine period. A period runs from one NC opening to
the next; the opening is the STEP event that starts phase E, so the E/W split
is taken from the contact state: **E while the NC contact is open**, **W while
it is closed**. The analog model has no physical edge-relay delay, so this is
a documented mapping, not a measured one.

## Documented simplification (period-granularity coupling)

The machine's phase schedule - how many relays are energized in each phase of
each period - is **timing independent**: the relay machine is a clocked
sequential circuit whose state sequence does not depend on how long a period
lasts. The schedule is therefore solved once with the uncoupled clock, and
the buzzer is then integrated with that fixed load schedule. The loop is
closed in `--test`: the coupled periods are fed back into the machine and the
schedule and trace must come out identical. There is no per-step feedback from
the buzzer waveform into the machine solver.

Other simplifications:

* every relay coil is one resistance `Rcoil = 1500 ohm` (12 V, 8 mA), whether
  it is a latch, a sense relay or a clock relay;
* the supply is a single ideal source with one series resistance; wiring,
  contact resistance and coil inductance of the machine relays are ignored;
* the buzzer is started from rest and runs 10 unloaded openings before the
  machine schedule is applied; the periods of the first loaded cycles include
  the step transient and are reported as they are;
* `Rs = 5 ohm` is the nominal series resistance for the five-program report,
  `Rcoil = 1500 ohm` for the sweep.

## Results (`--test`, Rs = 5 ohm, Rcoil = 1500 ohm)

The uncoupled baseline is `analyze(Params()).period = 5.2887 ms`. The
five-program periods:

| program | mean period | delta vs baseline | total time | periods |
|--------:|------------:|------------------:|-----------:|--------:|
| 1 | 5.3470 ms | +1.1023 % | 101.5936 ms | 19 |
| 2 | 5.3471 ms | +1.1042 % | 101.5958 ms | 19 |
| 3 | 5.3453 ms | +1.0707 % |  69.4884 ms | 13 |
| 4 | 5.3436 ms | +1.0389 % |  85.4971 ms | 16 |
| 5 | 5.3490 ms | +1.1402 % |  53.4899 ms | 10 |

Aggregate (all periods of all programs): **+1.0884 %**.

R sweep on program 1's schedule:

| Rs (ohm) | mean period | delta | total (19 periods) |
|---------:|------------:|------:|-------------------:|
|  0 | 5.2900 ms | +0.0240 % | 100.5100 ms |
|  5 | 5.3470 ms | +1.1023 % | 101.5936 ms |
| 20 | 5.5621 ms | +5.1696 % | 105.6806 ms |

At `Rs = 0` the loaded voltage is `V0` for every step, so the integration is
the uncoupled one. It measures 5.2900 ms against the 5.2887 ms baseline: the
0.024 % difference is the baseline's own residual transient average
(`analyze()` averages from the second cycle, jitter 0.07 %), not a coupling
effect. The test accepts `Rs = 0` within 0.1 %.

## Verification

`--test` checks, for each of the five programs:

* the machine is constructed with no drivers and no solved/seeded circuit;
* `reset()` drives only `RESET` (no bank load, no latch seed) and the bank is
  held by the strap contacts (`check_bank`);
* the (PC, A, C) trace equals the plain-Python `emulate(program)`, the final A,
  OUT, carry and C match;
* the register D inputs, LOAD lines, SEL nodes and clock node are never driven
  from Python;
* the coupled periods reproduce the same phase schedule and trace when fed
  back into a fresh machine.

It also resets a probe from eight arbitrary injected latch states, checks the
`Rs` sweep is monotone, and that `Rs = 0` reproduces the uncoupled limit.
