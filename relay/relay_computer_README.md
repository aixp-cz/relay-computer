# Relay computer (`relay_computer.py`)

The final integration: the buzzer clocks the whole machine. `full_machine.py`
still had two Python-driven clock nodes (`SEQ.STEP`, `FM.PHASE`); here both are
relay nodes.

    python relay/relay_computer.py --test
    python relay/relay_computer.py --run

The build reuses:

* `full_machine.FullMachine` (direct relay datapath, one-hot sequencer ring,
  two-phase E/W shadow/carry interlock);
* `clock.Buzzer` and the contact-level edge detector from
  `clocked_counter.py` (`DelayedRelay`, `solve_frozen`).

## Clock wiring

Three relays are added on top of `FullMachine` (158 relays):

| relay | coil | role |
|-------|------|------|
| `RC.buzz.K` | `RC.K` | buzzer relay; contacts form the edge detector |
| `RC.edge.E` | `RC.K` | delayed edge relay (pulls in one tick after K) |
| `RC.PHASE.K` | `SEQ.STEP` | inverter: `FM.PHASE = NOT SEQ.STEP` |

The STEP pulse is the series contact

    VCC -- K.NO -- mid -- E.NC -- SEQ.STEP
    SEQ.STEP -- E.NO -- GND        (pull-down)
    SEQ.STEP -- K.NC -- GND        (pull-down)

so `STEP = K and not E`: exactly one tick per buzzer period, on the rising edge
of the buzzer relay. The inverter drives the existing `FM.PHASE` node:

    RC.PHASE.K.NC : VCC - FM.PHASE
    RC.PHASE.K.NO : FM.PHASE - GND

## Timing

The buzzer has `PULL_IN = 3`, `DROP_OUT = 2`, so the period is **5 ticks** and
there is one STEP pulse per period. With `PHASE = NOT STEP`:

| tick | STEP | PHASE | phase | action |
|------|------|-------|-------|--------|
| pulse tick | 1 | 0 | E | ring advances K <- M; shadow transparent, A/C frozen |
| other 4 ticks | 0 | 1 | W | shadow holds; A/C and carry latch load |

The two-phase interlock of `FullMachine` still holds: during E the shadow
captures the adder sum of the *new* state, during W the registers load from the
held shadow. There is no `A := A + 3` combinational loop, and no clock node is
toggled inside a tick.

The boot settle leaves the clock in W, which executes the initial LDI
(`A := 0`, harmless). Every later instruction follows one STEP pulse.

## Verification

`--test` checks:

1. the measured buzzer period is `PULL_IN + DROP_OUT = 5`;
2. the multiply program (C preloaded to 5) runs to HLT under the relay clock
   with final A == 15, C == 0, OUT == 15;
3. `Circuit.drivers` is **empty** - no Python driver steers any node. The
   boot/seed inputs are latch seeds (`SEQ.K.LDI.K`, the C bits), not drivers;
4. every tick has `STEP` equal to the edge-detector prediction and
   `PHASE == NOT STEP`, and `SHADOW_LOAD == NOT PHASE`;
5. on every STEP pulse (phase E) A and C are unchanged;
6. the `(state, A, C)` trace equals `machine.emulate(*multiply_program())`.

Expected output:

    RELAY COMPUTER OK 15
    CLOCKED BY RELAYS
    BUZZER PERIOD 5
    PERIODS TO HLT 18
    TOTAL RELAYS 161

`--run` prints one line per instruction period (period number, state, A, C,
energized relays) and ends with `3 * 5 = 15`. Period number 0 is the boot LDI,
period 17 is HLT, i.e. 17 STEP pulses after boot.

## Relay count

| part | relays |
|------|--------|
| `full_machine.FullMachine` (machine + sequencer + shadow/carry) | 158 |
| buzzer relay, edge relay, PHASE inverter | 3 |
| **total** | **161** |

## Simplifications / honesty notes

* **No node still comes from Python.** `SEQ.STEP` and `FM.PHASE` are relay
  nodes; `Circuit.drivers` is empty.
* The clock *source* is the discrete-time buzzer / delayed-edge model from
  `clock.py` / `clocked_counter.py`. Its two relay states (`RC.buzz.K`,
  `RC.edge.E`) are advanced tick by tick in Python and frozen into the
  fixed-point solve, exactly as `clocked_counter.py` does. This is the clock
  oscillator itself, not a driven logic node: the instantaneous relay solver
  cannot model pull-in / drop-out delay.
* Power-on presets (C = 5 and the ring's LDI token) are seeds of relay latch
  states, like `machine.boot`. After boot every register update goes through
  relay contacts.
* The state ring has no reset line (inherited); boot seeds the LDI latch once.
* The adder, registers, sequencer and two-phase interlock are unchanged from
  `full_machine.py`; only the two clock drivers were replaced.
