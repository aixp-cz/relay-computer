# Full relay machine (`full_machine.py`)

The sequencer's control lines directly drive the accumulator datapath. No
Python code routes a value into the adder or into a register during operation;
the only Python-driven nodes are the two clock lines.

    python relay/full_machine.py --test
    python relay/full_machine.py --run

The build reuses `sequencer.RelaySequencer` for the one-hot state ring, the JNZ
branch and the control decode (`LDI_EN`, `ADD_EN`, `DEC_EN`, `A_LOAD`,
`C_LOAD`, `HALT`), and `machine.py`'s relay adder, registers and D latches.

## Two-phase STEP

One instruction is one E/W pair. `FM.PHASE` is the Python clock input; relay
`FM.P` follows it.

| phase | `FM.PHASE` | `FM.P` | shadow `SHADOW_LOAD` | A/C `LOAD` | action |
|-------|------------|--------|----------------------|------------|--------|
| E (evaluate) | 0 | released | 1 (transparent) | 0 | adder settles into the shadow |
| W (write)    | 1 | energised | 0 (holds) | decoded state line | A/C and carry latch load |

During E the adder inputs are wired from the register Q nodes:

* adder A input: `A.q` in ADD, `C.q` in DEC, GND otherwise;
* adder B input: constant 3 in ADD, constant 15 in DEC, GND otherwise;
* carry in: the carry latch in ADD, GND otherwise.

All of those selections are contacts of the state relays `K.ADD`, `K.DEC` and
`K.LDI`. The A D input is the shadow sum in ADD (GND in LDI), and the C D input
is the shadow sum in DEC.

## Interlock

This is option (a) of the task: a **shadow/result register**.

    E:  A.q --> adder --> shadow (EN=1, transparent)
    W:  shadow.q --> A/C D input   (A/C LOAD=1, shadow EN=0 holds)

While W is active the shadow register cannot change, so the adder output is
disconnected from the register D inputs in effect. The A register may change
during W, the adder may recompute from the new A, but that new sum only reaches
the shadow D inputs, whose enable is 0. No `A := A + 3` combinational loop can
form. The switch is made by `FM.P` contacts, not by Python.

The carry is a relay latch as well. The shadow register is 5 bits: the four sum
bits plus carry-out. During W of an ADD the carry latch loads the shadow carry;
it holds during E and is used as carry-in for that ADD.

## Carry behaviour and stress case

`--test` also runs a manual ADD sequence with A preset to 15:

* 15 + 3 = 18, so the 4-bit result is 2 and carry-out is 1;
* the carry is latched, so the next ADD computes 2 + 3 + 1 = 6 with carry 0.

The output is:

    CARRY STRESS OK 15+3 -> A=2 carry=1; 2+3+1 -> A=6 carry=0

The adder is a 4-bit ripple-carry adder, so the A register wraps modulo 16;
overflow is visible only in the carry latch. DEC uses `C + 15` with carry-in 0
and does **not** update the carry latch, matching `machine.emulate`.

## Verification

`--test` checks:

1. the multiply program with C preloaded to 5 finishes with A=15, C=0, OUT=15;
2. the only `Circuit.drivers` are the clock nodes (`SEQ.STEP`, `FM.PHASE`), so
   no Python driver steers the datapath;
3. in every state, phase E leaves A and C unchanged;
4. in phase W, A/C equal the shadow captured in E exactly when their LOAD line
   is active, and do not change otherwise; the carry latch equals the shadow
   carry on ADD;
5. the `(state, A, C)` trace equals `machine.emulate(*multiply_program())`;
6. the carry stress sequence above.

Expected output:

    DIRECT DATAPATH OK 15
    PHASES OK
    TRACE MATCH
    TOTAL RELAYS 158
    CARRY STRESS OK 15+3 -> A=2 carry=1; 2+3+1 -> A=6 carry=0

`--run` prints one line per state with the energized relay count and ends with
`3 * 5 = 15`.

## Relay count

| part | relays |
|------|--------|
| base machine + sequencer ring (`sequencer.py`) | 127 |
| phase relay, 5-bit shadow register, carry latch, input mux contacts | 31 |
| **total** | **158** |

## Simplifications / honesty notes

* The clock is still Python-driven: `SEQ.STEP` and `FM.PHASE` are harness
  drivers. Everything they switch is relay contacts. A relay clock could
  replace them later without touching the datapath.
* Power-on preload of C (5) and of the ring's LDI token is a seed of relay latch
  states, like `machine.boot`. After boot every register update goes through
  relay contacts.
* The state ring has no reset line (inherited from `sequencer.py`); boot seeds
  the LDI latch once.
* The adder is the existing 4-bit ripple-carry relay adder; no new arithmetic
  was invented.
* The carry latch is real, not a constant 0. It is loaded only on ADD, so DEC
  and LDI leave it unchanged, as `machine.emulate` does.
