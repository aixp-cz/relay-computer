# coupled_transitions.py -- cohort armatures and continuous relay transitions

`coupled_coils.py` already gives every energized machine relay coil its own RL
current and integrates the buzzer against that per-coil load.  What it still
does instantly is the *relay itself*: at every NC crossing the machine is
re-solved and the energized set jumps from the old state to the solved new
state in zero time.

`coupled_transitions.py` gives the machine relays an armature, so a contact
changes only after the armature has physically travelled.  The relay network
state is the **settled contact set**, and the load that the machine presents to
the shared supply follows it.

## Model

### Buzzer and per-coil supply (unchanged from `coupled_coils.py`)

Shared supply `V0` behind `Rs`; only coils connected to the supply load it,
freewheeling currents are excluded:

```
V = V0 - Rs * (sum of settled energized coil currents)      NC open
V = V0 - Rs * (i_buzzer + sum of settled energized coils)   NC closed

buzzer coil:  NC closed: L di/dt = V - R i
              NC open:   L di/dt = - R i          (freewheels, not in V)
machine coil: energized: L di/dt = V - Rcoil i
              released:  L di/dt = - Rcoil i      (freewheels, not in V)
```

Energized coils are grouped into cohorts (exactly as in `coupled_coils.py`:
identical coils with the same current history are one state).

### Armature per cohort

Each cohort carries an armature position `x` and velocity `v` obeying the
mechanical equation of `analog_clock.Params`:

```
m x'' + b x' + k x = c_m i^2
```

with `m = 1e-4 kg`, `b = 0.05 N s/m`, `k = 100 N/m`, `x0 = 0`,
`x_open = 150 um`, `x_close = 80 um` reused unchanged.

A NO contact closes (and the NC contact opens) only when `x` reaches
`x_open`; the NC contact closes again only when `x` falls back to `x_close`.
That is the same hysteresis as the buzzer, applied to every machine relay.

#### The magnetic coefficient

`analog_clock.Params.c = 5 N/A^2` belongs to the buzzer coil, whose resistance
is `R = 100 ohm`.  A machine relay coil has `Rcoil = 1500 ohm`, so at the same
12 V it carries `1/15` of the current.  With the buzzer's `c` its static
deflection would be

```
c (V/Rcoil)^2 / k = 5 * (8 mA)^2 / 100 = 3.2 um
```

which is far below `x_open = 150 um`: the relay could never pull in.  The force
coefficient is therefore scaled by `(Rcoil/R)^2`:

```
c_m = c * (Rcoil / R)^2 = 5 * 225 = 1125 N/A^2
```

so at nominal current a machine relay produces the same magnetic force as the
buzzer at *its* nominal current, and the shared mechanics give a comparable
pull-in time.  This is a documented scaling assumption, not a measurement.
Everything else (`m, b, k, x0, x_open, x_close`) is reused unchanged.

Measured armature times for one relay at nominal current:

| event | condition | time |
|---|---|---|
| pull-in | `x: 0 -> x_open` with current rising, `tau = L/Rcoil = 66.67 us` | ~0.79 ms |
| release | `x` from static equilibrium `c_m i0^2/k = 720 um` to `x_close` while the current decays | ~1.75 ms |

## How a transition is committed (the settle criterion)

At a buzzer crossing the machine is solved exactly as before (the existing
fixed-point relay solve).  That gives the target energized set `T`; let `S` be
the settled set before the solve.  The relays in `S xor T` are grouped:

* all pull-ins share the target coil current (they all start at 0 and see the
  same terminal voltage), so they are one group;
* releases are grouped by the current of the cohort they leave.

For each group the armature is integrated from its settled start position with
the group's RL current trajectory (rise for a pull-in, decay for a release).
The phase settle time is the **largest** crossing time of the groups:

```
tau_settle = max over changing cohorts of
    time for x to reach x_open   (relay pulling in)
    time for x to reach x_close  (relay releasing)
```

i.e. the phase commits when *every* changing contact has crossed its
threshold.  The coil set that loads the supply is switched to `T` at
`t_cross + tau_settle`, not at `t_cross`: until the contacts have moved, the old
coils remain connected, and the pending new coils are driven but excluded from
the supply drop (the same policy already used for freewheeling currents).  The
switch is handled as an event inside the integration step, so it does not
degrade the order of the buzzer integration.

If a buzzer crossing arrived before a transition settled, the transition would
be forced at that crossing.  For all five programs this never happens (checked
by `--test`: `NO TRANSITION OVERRAN A CROSSING`).

The machine's register/PC values are read from the solved target.  They do not
change while an armature travels (the machine holds during a phase), so the
trace row equals the target; only its commit *time* is gated by the settle.

## Simplifications (honest list)

1. **Cohorts, not 833 armatures.**  Coils sharing a current history share one
   armature; `coupled_coils.py` already merges them to `1e-12 A`.
2. **One settle wave per phase.**  `T` is the final fixed point, so every
   changing relay is integrated at once with its target current.  The causal
   order inside the wave (relay A closing before B receives current) is not
   resolved; collapsing it can only *shorten* the estimated settle time.
3. **Pending current is not in the supply drop.**  While an armature travels,
   its coil current is modelled (to drive the force) but, like a freewheeling
   current, does not lower the terminal voltage until the contact settles.
4. **Static-equilibrium start positions.**  A releasing armature starts at
   `c_m i0^2/k` (where it held while energized) and a pulling one at rest.
   Every phase is asserted to settle before the next, so no half-travelled
   armature is carried across a crossing.
5. **The magnetic coefficient is scaled** for the machine coil resistance as
   described above.

No convergence result is faked: the dt study below measures the order of the
full model, armature events included.

## Results (`python relay/coupled_transitions.py --test`)

```
CONTINUOUS TRANSITIONS OK
PROGRAM 1 MATCH ... PROGRAM 5 MATCH
NO SEEDS / NO WARMUP / RESET OK / DIRECT DATAPATH
SETTLE CRITERION: a phase commits when every changing cohort's armature has crossed its contact threshold (pull-in x>=x_open, release x<=x_close); tau = slowest cohort
NO TRANSITION OVERRAN A CROSSING (c_m=1125.0 N/A^2 from Rcoil=1500/100 ohm, tau_coil=66.67 us)

PERIOD PROGRAM 1 5.1444 ms
PERIOD PROGRAM 2 5.1450 ms
PERIOD PROGRAM 3 5.0462 ms
PERIOD PROGRAM 4 5.1044 ms
PERIOD PROGRAM 5 4.9580 ms
BASELINE 5.2887 ms
DELTA -3.6545 percent

Armature settle times, program 1 (x_open=150 um, x_close=80 um):
  phase   half   changed   cohorts   settle (ms)
  ------------------------------------------------
       2    E          95         3       1.6820
       3    W          54         2       1.6700
       4    E         102         3       1.6380
       5    W          49         2       1.6750
       6    E          95         3       1.6580
       7    W          28         3       1.6910
       8    E          96         3       1.6860
       9    W          56         2       1.6590
  settle over all phases: 1.6080 .. 1.6970 ms  (mean 1.6699 ms)
```

The settle time is dominated by the release (~1.7 ms) and is always shorter
than the shortest phase half (the W half is ~2.3 ms), which is why no
transition overruns.

## dt convergence (`python relay/coupled_convergence.py --test`)

The transitions scheme is run at `dt = 1e-5` and `5e-6` (and `2e-5` for the
order estimate), and its trace is verified against the emulation at both
steps.  Measured:

```
PROGRAM 1  scheme transitions
  dt | mean period (ms) | spread (ms) | max |diff| vs dt=1e-5 (ms) | rel diff (%)
  1.0e-05 |         5.144373 |    3.623759 |                 0.000e+00 |     0.000000
  5.0e-06 |         5.144373 |    3.623759 |                 5.289e-10 |     0.000000

PROGRAM 2  scheme transitions
  1.0e-05 |         5.145021 |    3.617694 |                 0.000e+00 |     0.000000
  5.0e-06 |         5.145021 |    3.617694 |                 5.295e-10 |     0.000000

TRANSITIONS max relative difference: 0.000000 percent  (tolerance 0.1 percent)
ORDER p (transitions) = 4.00 (from dt=2e-05, 1e-05, 5e-06)
CONVERGENCE OK
DT INDEPENDENT
```

## Usage

```
python relay/coupled_transitions.py --test
python relay/coupled_transitions.py --run 1     # trace, ends with the result
python relay/coupled_convergence.py --test      # includes the transitions scheme
```

Only the Python standard library is used.
