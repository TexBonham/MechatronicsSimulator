# From an empty folder to a scored run

One motor turns one lever by a quarter turn. You write three files, all below in full; they run as they stand, and
`tests/unit/test_design_guide.py` runs them on every change. A machine is one folder with the design's name, anywhere on your disk.
Set the repository up first (`README.md`); commands are given from its folder, with the folder `lever` beside it. A larger machine
made from this page, a belt lift that finds its home switch, lifts a part and holds it, is in `tests/fixtures/lift/`.

| File | What it holds |
|---|---|
| `lever/design.yaml` | The machine: bodies, joints, parts, wires, pins |
| `lever/firmware/lever.c` | The controller |
| `lever/firmware/channels.h` | The pin numbers, generated from the design |
| `lever/cases/L1.yaml` | What to run and what counts as a pass |

Every value carries its unit (`20 mm`, `1 kHz`). Lengths, masses and torques in any unit do; inside, all is SI.

## The machine

A motor moves nothing by itself. Each motorised joint needs this whole chain:

```text
 supply ---- rail ---- driver ==== motor ---- shaft joint ---- gear, belt or screw ---- joint to move
(24 V)   (power)      (vmot)    (coil_a,    (a small body of                          (the lever)
                        ^        coil_b)     its own turns)
                        | step, dir, enable
                   controller pins ---- firmware
```

The motor's shaft is a small body on a revolute joint of its own. The transmission ties that joint to the body it moves, and
is the only thing that does: a motor put straight on the lever's joint is refused.

- **Its state.** `status: draft` is still in work; a `release` leaves no value open. `source_hash`: its numbers' commit, or `unset`.
- **Bodies and joints.** A tree from `world`: each body hangs on its parent by one joint. `position` is in the parent's frame,
  a shape's in its own body's. No body should stand in another; nothing checks it.
- **Parts.** `type` says what a component is and `part` which one. One file per type under `mechsim/library/catalog/`: its pins and
  mounts, its parts and their values; those a part lists under `placeholders` come from no data sheet. A part's value can be set for one
  component under `overrides`, as the logic supply does. Materials are under `mechsim/materials/data/`.
- **Wires.** `wiring` joins pins, an output to an input. A rail then lists who draws from it; the list and the wires must agree.
- **Pins.** A pin the controller drives or reads is a signal of its component, named `<component>.<pin>`: `consumes` when the
  component reads it, `emits` when the controller does. `pin_bindings` puts it on a pin of the chip; `chips/stm32h7/chip.yaml` lists
  which pin has which mode. Take the digital pins in order from `PJ0` (outputs) and `PF0` (inputs).

`lever/design.yaml`:

```yaml
name: lever
version: 0.1.0
source_hash: unset
status: draft
description: One geared stepper turns a lever in the horizontal plane.
environment:
  gravity: [0 m/s**2, 0 m/s**2, -9.81 m/s**2]
  ambient_temperature: 293.15 K
bodies:
  - name: base
    material: aluminium_6063_t5_extrusion
    process: {kind: extrusion}
    geometry:
      kind: primitives
      shapes:
        - {shape: box, position: [0 m, 0 m, -30 mm], size: [100 mm, 100 mm, 20 mm]}
  - name: motor_shaft
    material: bearing_steel_52100
    process: {kind: machined}
    geometry:
      kind: primitives
      shapes:
        - {shape: cylinder, position: [0 m, 0 m, 0 m], radius: 2.5 mm, length: 20 mm}
  - name: lever
    material: aluminium_6063_t5_extrusion
    process: {kind: extrusion}
    geometry:
      kind: primitives
      shapes:
        - {shape: box, position: [100 mm, 0 m, 0 m], size: [200 mm, 30 mm, 10 mm]}
joints:
  - name: base_mount
    type: fixed
    parent: world
    child: base
    placement: {position: [0 m, 0 m, 100 mm]}
  - name: motor_spin
    type: revolute
    parent: base
    child: motor_shaft
    placement: {position: [0 m, 0 m, -58 mm]}
    axis: [0.0, 0.0, 1.0]
    angular:
      - {friction: 0 N*m, damping: 0 N*m*s/rad, backlash: 0 rad}
  - name: lever_joint
    type: revolute
    parent: base
    child: lever
    placement: {position: [0 m, 0 m, 0 m]}
    axis: [0.0, 0.0, 1.0]
    angular:
      - {friction: 0 N*m, damping: 0 N*m*s/rad, backlash: 0 rad}
components:
  - name: lever_motor
    type: stepper_behavioral
    part: nema17_class_generic
    mechanical:
      - {mount: face, body: base}
      - {mount: shaft, joint: motor_spin}
  - name: lever_gear
    type: gear_pair
    part: gear_pair_generic_20to1
    mechanical:
      - {mount: input, joint: motor_spin}
      - {mount: output, body: lever}
  - name: lever_driver
    type: step_dir_driver
    part: step_dir_driver_generic
    signals:
      - {name: lever_driver.step, pin: step, direction: consumes}
      - {name: lever_driver.dir, pin: dir, direction: consumes}
      - {name: lever_driver.enable, pin: enable, direction: consumes}
  - name: motor_supply
    type: power_supply
    part: psu_24v_10a_generic
  - name: logic_supply
    type: power_supply
    part: psu_24v_10a_generic
    overrides: {output_voltage: 3.3 V, max_current: 1 A}
wiring:
  - {source: motor_supply.v_out, destination: lever_driver.vmot}
  - {source: motor_supply.gnd, destination: lever_driver.gnd}
  - {source: lever_driver.coil_a, destination: lever_motor.coil_a}
  - {source: lever_driver.coil_b, destination: lever_motor.coil_b}
pin_bindings:
  - {signal: lever_driver.step, pin: PK0, mode: pulse_output}
  - {signal: lever_driver.dir, pin: PJ0, mode: digital_output}
  - {signal: lever_driver.enable, pin: PJ1, mode: digital_output}
power:
  rails:
    - {name: motor_power, supply: motor_supply, consumers: [lever_driver]}
    - {name: logic, supply: logic_supply, consumers: []}
  controller_rail: logic
firmware:
  path: firmware
  application: firmware
  chip: stm32h7
  tick_rate: 1 kHz
  state_codes: {1: turning, 2: done}
```

## The firmware

C11, four functions. The simulator calls `mechsim_app_init` once and `mechsim_app_tick` at every control tick, with the inputs
latched and the outputs zeroed: what a tick does not write is 0 for that tick. The other two say how the code was built.
`board_interface/mechsim_board.h` holds the inputs and outputs, and is all the code may include beside its own headers and those C
provides without a library (`stdint.h` and the like).

The design's `application` names the folder of the C files, beside `design.yaml`; all are compiled, and a warning is an error. `path`
names what builds them, the simulator's own `firmware`. `state_code` is the controller's state in the case and the report; the design's
`state_codes` names each value, the one at power on too.

A quarter turn: the motor makes 200 full steps a turn, the driver divides each by 16, the gear by 20: 200 x 16 x 20 = 64000 pulses a
turn, 16000 a quarter. At 8 pulses a tick that takes 2 s. A heavier machine needs a ramp; `firmware/app/arm/arm.c` has one.

`dir` high turns the shaft joint to plus: counter-clockwise when its `axis` points at you. The joint that a belt, screw or gear moves
then goes to plus along or about its own `axis`; a gear with a negative `ratio` turns it to minus. If that is the wrong way for the
machine, turn the moved joint's `axis` round or write `dir` low.

`lever/firmware/lever.c`:

```c
#include "mechsim_board.h"
#include "channels.h"

#define PULSES_PER_QUARTER_TURN 16000u
#define PULSES_PER_TICK 8u
#define STATE_TURNING 1u
#define STATE_DONE 2u

static uint32_t g_pulses_sent;

void mechsim_app_init(void)
{
    g_pulses_sent = 0u;
}

void mechsim_app_tick(const mechsim_board_inputs *inputs, mechsim_board_outputs *outputs)
{
    (void)inputs;
    outputs->digital_out[MECHSIM_CH_LEVER_DRIVER_ENABLE] = MECHSIM_LEVEL_HIGH;
    outputs->digital_out[MECHSIM_CH_LEVER_DRIVER_DIR] = MECHSIM_LEVEL_HIGH;
    outputs->state_code = STATE_DONE;
    if (g_pulses_sent < PULSES_PER_QUARTER_TURN) {
        outputs->step_count[MECHSIM_CH_LEVER_DRIVER_STEP] = PULSES_PER_TICK;
        g_pulses_sent += PULSES_PER_TICK;
        outputs->state_code = STATE_TURNING;
    }
}

uint32_t mechsim_app_tick_hz(void)
{
    return (uint32_t)MECHSIM_APP_TICK_HZ;
}

uint32_t mechsim_app_board_interface_version(void)
{
    return (uint32_t)MECHSIM_BOARD_INTERFACE_VERSION;
}
```

`channels.h` gives each bound signal its number, `MECHSIM_CH_<COMPONENT>_<PIN>`. This writes it, and again whenever the design
changes: `validate` and `run` refuse one that is not the design's.

```sh
uv run mechsim channels ../lever/design.yaml
```

## Sensors and other inputs

The lever reads nothing. `designs/arm/design.yaml` has an encoder, a switch and a brake for each of its two joints, and
`firmware/app/arm/arm.c` reads them; `designs/gantry/design.yaml` has the ones for joints that slide.

- **What it reads.** A sensor names its joint under `senses`: `incremental_encoder` and `rotary_limit_switch` for a joint that turns,
  `linear_encoder` and `limit_switch` for one that slides. A switch adds the `position` where it changes and `actuate_above`: pressed
  above it (`true`) or below (`false`). A `brake` names the joint it holds under `acts_on`: a motor's shaft joint, not the geared one.
- **Its signals.** What a sensor sends has `direction: emits`. An encoder's two channels go on two pins that count, in mode
  `counter_input`, `channel_a` first: `PA15` and `PB3`, `PA6` and `PA7`, `PB6` and `PB7`, or `PH10` and `PH11`. A switch goes on a level
  pin, `digital_input`. The pins that make pulses, `pulse_output`, are `PK0` to `PK7`: a driver's `step`.
- **In the firmware.** `inputs->digital_in[<channel>]` is the switch's level: `MECHSIM_LEVEL_HIGH` while it is pressed, or while it is
  not when its part has `normally_open: false`. `inputs->counter_delta[<channel>]` is what the channel counted in the tick just ended:
  add up both channels, tick after tick, for the position. The arm's encoder counts 2400 a turn.

## A joint that slides, and a part to hold

The lift's lines, the first two lists in its design and the last in its case:

```yaml
joints:
  - name: slide
    type: prismatic
    parent: column
    child: carriage
    placement: {position: [0 mm, 0 mm, 250 mm]}
    axis: [0.0, 0.0, 1.0]
    linear:
      - {limits: {lower: -10 mm, upper: 290 mm}, friction: 0 N, damping: 0 N*s/m, backlash: 0 mm}
components:
  - {name: gripper, type: end_effector, part: my_gripper_1kg, mechanical: [{mount: attach, body: carriage}]}
initial_state:
  payload: {attached: true, body: carriage, mass: 0.5 kg}
```

- **`limits`** are the end stops, measured along `axis` from the joint's `placement`; without them the joint has no end. The body stops
  dead there and no line of the report says so: let a criterion keep it away, as the lift's `minimum` above -9 mm does.
- **`friction`** is a constant force against the motion, **`damping`** a force per speed, **`backlash`** the drive's play, half to a side.
- **The tool** is a part with a `mass` and a `capacity`, on the body that carries it. **The `payload`** names that body, not the tool.
  It becomes a solid box of 100 mm on every side, fixed below the body: its centre is 60 mm further below the body's origin
  than the farthest reach of the body's shapes from it, in whichever direction: 120 mm on the lift. No field states another size or
  place: if it matters, make the part a body of your own on a `fixed` joint, held for the whole run and seen by no tool's rating.
  It is fixed to its body: what is to hang and swing needs a hook, a body on a joint of its own, as in the next section.
- **Nothing touches anything** in a design without `contact` under its `environment` (the gantry has it): a payload or a body that
  stands in another at some point of the motion goes through it, and no line says so.

**Is it too heavy for the tool?** The run asks only if there is an `integrity.yaml` beside the design with `schema_version: 1` and
`checks: [{check: rating}]`. The report then has this line, or one with `FLAGGED` for a load above the capacity:

```text
rated load of 'gripper': at most 0.795 kg, at 0.013 s, within the capacity of 1 kg (part my_gripper_1kg).
```

A flagged load does not fail the case by itself. This line under the case's `criteria` does it:

```yaml
- {name: gripper_holds_it, check: value, quantity: "rated_load:gripper", statistic: maximum, comparison: at_most, limit: 1 kg}
```

**A hanging load drops when the run starts.** Every belt, screw and gear starts without stretch, and an enabled driver holds its motor
from the third tick on. The load falls until the belt carries it, and swings: after 13 ms the lift's part pulls 1.6 times its weight,
and one of 0.7 kg is flagged on the 1 kg gripper. The case has two ways round it:

- `integrity: {evaluate_from: 500 ms}`: the checks of `integrity.yaml`, `rated_load`, `deflection` and `safety_factor` count from then
  on, `missed_steps` and `torque_margin` from the motor's last standstill before it, the other criteria from 0 or their own `window`.
- `physics: {static_start: true}`, with an `evaluate_from` of two physics steps or more, `2 ms` at the default step: the run starts at
  rest, the belt stretched. A `brake` on the motor's shaft must hold the joint before the firmware does, or it falls to its stop at once.

## A body that bends

A tube clamped at its joint, with a hook at its end, for a lever that turns in the vertical plane, with
`gravity: [0 m/s**2, -9.81 m/s**2, 0 m/s**2]`. The hook is a body as any other, its origin at `hook_joint`:

```yaml
bodies:
  - name: lever
    material: aluminium_6063_t5_extrusion
    process: {kind: extrusion}
    mass_properties:
      {mass: 1 g, com: [200 mm, 0 mm, 0 mm], inertia: {ixx: 1e-7 kg*m**2, iyy: 1e-7 kg*m**2, izz: 1e-7 kg*m**2}}
    geometry: {kind: primitives, shapes: [{shape: box, position: [200 mm, 0 mm, 0 mm], size: [400 mm, 25 mm, 25 mm]}]}
    flexible:
      section: {length: 400 mm, shape: {kind: tube, outer_diameter: 25 mm, inner_diameter: 21 mm}}
      supports: [clamped, free]
      segments: 8
      carries: [hook_joint]
      damping_ratio: "0.02"
joints:
  - {name: hook_joint, type: revolute, parent: lever, child: hook, placement: {position: [400 mm, 0 mm, 0 mm]},
     axis: [0.0, 0.0, 1.0], angular: [{friction: 0 N*m, damping: 0.02 N*m*s/rad, backlash: 0 rad}]}
```

- **It runs along the body's x** from the origin and bends in the plane of its x and y alone. `supports` are its two ends: `clamped`
  or `pinned` at the origin, then `free`, `roller` or `clamped`. `segments` are the stiff pieces it is made of.
- **`carries`** names every joint that hangs on it: the load of one left out does not bend it, and no line says so.
- **It weighs its section and the body's own mass**, and the report gives both. State in `mass_properties` only what the section
  leaves out, here next to nothing. Half a segment at a clamped origin weighs nothing: of the tube's 155 g the run has 146 g.
- **Judge** `deflection:lever` and `safety_factor:lever`, `minimum` `at_least` your factor. Both need an `integrity.yaml` beside the
  design, with `schema_version: 1` and `checks: [{check: strength}, {check: deflection}]`.
- **The load bends it and does not swing with it**: the machine moves as if the body were stiff. That does for what is slow. A blow, such
  as a brake that catches, comes out wrong twice: the drop, the swing and the pull leave the bend out, and the body rings alone, which a
  line gives in times of the load's steady pull. Then leave `flexible` out, state the body's whole mass, and give the gear that turns it
  less `stiffness`: with the load at the far end 1 / (1 / k + L / (3 E I)). An arm fell 0.7 degrees when its power failed, and 0.9 with
  the bend in its gear; one longer and thinner 0.9, and 4.4. A motor with little torque to spare can lose steps that way, too.
- **The stress after a blow**, of a body clamped to the joint that turns it in the plane it bends in, with nothing else on it but its load
  (no counterweight), is the moment of that joint over the section's modulus, I / c. Take the largest in
  `physics/joints/reaction_moment` of the run's `.h5`, a row per joint in the order of the `names` at `physics/joint_positions`, and
  compare with the least yield of the material's file. On the first arm that gave 17 MPa, as the soft gear did; the ringing tube read 31.

## The case

What to run, for how long, and what counts as a pass. `controller_mode: native` runs the firmware on your computer.

`lever/cases/L1.yaml`:

```yaml
id: L1
title: A quarter turn in two seconds
design: {name: lever, version: 0.1.0}
controller_mode: native
seed: 1
initial_state:
  joints:
    - {joint: lever_joint, position: 0 rad, velocity: 0 rad/s}
  controller: {state: turning}
end: {at: 2.5 s, max_duration: 2.5 s}
criteria:
  - name: a_quarter_turn
    check: value
    quantity: joint:lever_joint.position
    statistic: final
    comparison: within
    target: 90 deg
    limit: 0.5 deg
  - name: no_overshoot
    check: value
    quantity: joint:lever_joint.position
    statistic: maximum
    comparison: at_most
    limit: 91 deg
```

An `id` is capitals, digits and `_`, a capital first and a digit last, and the file is `L1.yaml` or opens with `L1_`. Angles are
printed in `rad`: 1 rad is 57.3 degrees. A `value` compares one `statistic` of a quantity with a limit: `final`, `minimum`,
`maximum`, `peak_absolute`, `amplitude` (half of highest less lowest), or `mean` over a `window: {start: 6 s, end: 7 s}`, which each
of them can have. `test_cases/` shows the other checks: `event`, `interval`, `settle_time`, `hold_band`, `no_motion`, and
`no_overlap`, which is of commands the firmware logs, not of bodies. These are the quantities there are:

| Kind | Example | Unit | What it reads |
|---|---|---|---|
| `joint` | `joint:slide.position` | m | Where a joint is, `rad` for one that turns; `.velocity` how fast it goes |
| `pose` | `pose:carriage.z` | m | How far a body is, along `x`, `y`, `z`, from where it is with every joint at 0; `.roll`, `.pitch`, `.yaw` in `rad` |
| `swing` | `swing:carriage.payload` | rad | The angle between straight down and the line from the first body to the second; `.x` its part along x |
| `signal` | `signal:home_switch.out` | none | A pin of `signals`: a level is 0 or 1, a `step` pin gives the pulses of each tick |
| `rail` | `rail:motor_power.voltage` | V | A power rail; without `.voltage` 1 for on and 0 for off |
| `missed_steps` | `missed_steps:lift_motor` | none | Full steps the motor lost. Judge its `final`, `within` 0.25 of 0: steps lost the other way read below 0. While the motor turns it reads up to about 0.6 with none lost |
| `torque_margin` | `torque_margin:lift_motor` | N m | What the motor can give at its speed less what the load asks; its `minimum` above 0 is enough where `missed_steps` stays 0 too. Leave a quarter of `holding_torque` to spare: a rotor that swings about its step asks for more than the load |
| `count` | `count:state.lifting` | none | How often so far: a `state`, a `fault` or an operator's `message` |
| `fault` | `fault:overload` | none | 1 while the controller reports this fault of the design's `fault_codes` |
| `deflection` | `deflection:rail_x` | m | How far a body with `flexible` bends |
| `safety_factor` | `safety_factor:rail_x` | none | The least over the run, of a body with `flexible` |
| `rated_load` | `rated_load:gripper` | kg | The most a tool carried, once `integrity.yaml` lists `rating`: at rest its load's mass, more while it lifts off |
| `state` | `state:holding` | none | Not for a `value`, and `validate` refuses it there: for `check: event`, which asks whether the controller entered it within the `window`, not whether it was in it |

**A power failure** is a line of the case: `faults: [{kind: power_loss, rail: motor_power, start: 1 s, end: 1.5 s}]`. In between, a
driver on that rail lets its motor go and a brake on it closes. A controller whose own rail fails stops, and starts anew when it is
back. Twice the `amplitude` of its joint over that window is the whole swing: the load fell that far at most, less if it first rose.

## Check, run, read

```sh
uv run mechsim validate ../lever/design.yaml ../lever/cases/L1.yaml --design ../lever/design.yaml
uv run mechsim run ../lever/cases/L1.yaml --design ../lever/design.yaml --out ../lever/runs
```

`validate` runs nothing. It names every mistake it can see at once, but a value that is not written right, such as a wrong unit, hides
the names that do not exist and the wires that are missing: repair, and ask again until it says `valid`. Its warnings come only then.
`run` builds the firmware (CMake and your C compiler), simulates and prints the report: what the simulator approximated, then a line per
criterion, measured value and limit. It ends with 0 for a pass, 1 for a fail, 2 for an `ERROR`: the case could not run to its end, and its
`error:` line says why, or it did and a criterion reads what the run cannot vouch for, such as the strength of a body its load shook too
hard. That criterion's line says why, a line on the part what to do; the others hold. `lever/runs/L1-seed1.h5` holds every recorded series.

**An `approximation:` line** says what the simulator simplifies, what that does to the numbers of this run, and what to do. Most end with
`Nothing to do`; read the others. Under `so in every run` stands what is no different in the next run. Every line in full, with its
formulas, is in the archive (the notes are under `meta_notes`), and `uv run mechsim replay ../lever/runs/L1-seed1.h5` prints those a
sensor or an amplifier wrote on the way, and what happened when: the fault the firmware reported, a motor that stalled:

```bash
uv run python -c "import h5py, json; print(*json.loads(h5py.File('../lever/runs/L1-seed1.h5').attrs['meta_approximations']), sep='\n')"
```

**First the motor's line.** The simulator goes in steps of 1 ms, the firmware's tick, and works out a stepper's pull once in each. That is
coarse for a motor: one that loses steps can seem to keep them, and with more `substeps` one that keeps them can lose some: a carriage on a
screw lost none at 1 ms, a step at 1 ms with 30 `substeps`, and none in all finer steps. So the line asks for
`rates: {physics_step: 0.2 ms}` in the case, or for a little less where your tick is no whole number of 0.2 ms. Do that before what the
other lines ask; the recording grows five times. Then do what the lines of that run ask until none names another number, however much torque
is to spare: a gear, belt or screw without `damping_ratio` rings on from a start to the next stop. At that step a shuttle passed with 0.025
N m to spare and lost five steps with the ten `substeps` its line asked for; a sled passed with half its motor's torque to spare and lost
one step with five, as in all finer runs. If a case with `static_start` ends there at its first step, leave that out and judge once the
machine has settled: `integrity: {evaluate_from: 1 s}`.

**`substeps`** are how many steps the simulator takes within each of those: a `physics: {substeps: 7}` in the case. The run takes up to
that many times as long, the recording stays as big. Where several lines name a number take the largest, run again, and trust what
stays. A run that ends with `moves too fast for a step` names a rope: run it again with ten times the `substeps`, on a machine with a
stepper at 0.2 ms as above. A body that bends and carries a joint can refuse a number, rarely: that run ends at its first step, and the
error names a number up to which each runs.

**`ringing dies out too soon`**, as in the lever's own: something in the machine, here the motor on its gear, swings faster than steps of
1 ms can follow, and its swings come out too small.

**Compare the numbers you judge between two time steps.** What is slow hardly moves: on the lift from 1 ms to 0.2 ms with 7 `substeps`
the end height by 0.013 mm, the least torque margin from 1.405 to 1.391 N m. A blow does, a brake that catches or a rope that snaps
taut, and it can read too high as well as too low: an arm that its brake caught pulled 3.93 kg on its hook at the default step and 3.09
kg with 13 `substeps`; with the load on a wire 3.6 kg, and 6.4 to 6.9 kg with 14 to 56. A rope can also jerk while it is slack where a
real one does not.

When the numbers are right, keep them: the first command writes a baseline, the second runs the cases again and says what changed:
a verdict, a value that moved, with both, and a file of the design.

```sh
uv run mechsim suite ../lever/cases --design ../lever/design.yaml --out ../lever/runs --write-baseline ../lever/cases/baseline.yaml
uv run mechsim suite ../lever/cases --design ../lever/design.yaml --out ../lever/runs
```

## Common mistakes

| `validate` says | It means | Add |
|---|---|---|
| `power: missing, so the controller` | Nothing powers the controller and the drivers | `power`, with a rail for each supply and `controller_rail` |
| `driver 'lever_driver': no supply reaches its pin 'vmot'` | The driver has no motor voltage | A wire from the supply to `vmot`, and the driver under the rail's `consumers` |
| `driver 'lever_driver': wired to rail 'motor_power' but not listed there` | Wires and `consumers` disagree | The driver under that rail's `consumers` |
| `motor 'lever_motor': nothing drives it` | No driver is wired to its coils | A driver, and wires for `coil_a` and `coil_b` |
| `motor 'lever_motor': no belt, screw or gear is on its shaft joint` | The motor turns its own shaft and nothing else | A transmission from the shaft joint to the body to move |
| `motor 'lever_motor': its shaft is on no joint` | The motor's `shaft` mount is not bound | `mount: shaft` with its joint, under the motor's `mechanical` |
| `driver 'lever_driver': the controller does not reach its pin 'enable'` | The pin has no signal | The signal, and its line under `pin_bindings` |
| `firmware.state_codes: missing` | The state the firmware reports has no name | `state_codes`, one name per value |
| `firmware.application: 'firmware' is no folder` | The C files are not where the design says | The folder, beside `design.yaml` |
| `firmware: 'firmware/CMakeLists.txt' builds no application for design 'lever'` | `application` is missing | `application: firmware` |

| `validate` warns, then says `valid` | What a run, whose report repeats the line, makes of it | Do |
|---|---|---|
| `motor 'lever_motor': no wire reaches its 'coil_b'` | It turns the motor as if one did; so with a part whose ground pin has none | The wire |
| `driver 'lever_driver': its 'lever_driver.step' is bound in mode digital_output` | The firmware's pulses never arrive | A pin with `pulse_output` |
| `encoder 'lever_encoder': no supply reaches its pin 'vcc'` | It counts as if one did | Wires for `vcc` and `gnd`, and the rail's `consumers` |
| `encoder 'lever_encoder': 'lever_encoder.channel_a' is bound to PB3` | It counts the right way, the real one backwards | The two pins changed over |
| `driver 'lever_driver': its pin 'vmot' gets 3.3 V` | It works at any voltage; so does every part with a supply pin | The supply its part asks for |
| `motor 'lever_motor': it is rated for 2.8 A` | It has the torque of its rated current, though the driver gives less | A driver for that current |
| `limit switch 'home_switch': it changes at` | Nothing presses it: the machine drives into its stop and loses steps | A `position` well inside `limits` |
| `limit switch 'home_switch': it reads pressed over` | It is pressed wherever the machine starts but at that end: home is where it stood | `actuate_above` the other way round |

## What is not simulated

- **A component weighs nothing in the motion**; the report names its mass. Where it matters, put it into the body's `mass_properties`.
- **Native firmware takes no time.** `controller_mode: emulated` runs the target's own code on an emulated chip.
- **A belt holds any pull.** Of the parts' own ratings the run only looks at a tool's, where you ask.
- **Bodies are rigid** unless the design makes one flexible, and parts stay at one temperature.
- **`validate` does not run the firmware.** Other `microsteps` than it counts with make every move wrong by that factor: let a criterion tell.

## Parts and types of your own

A part or component type of your own is a catalog file like those under `mechsim/library/catalog/`, in a folder beside
`design.yaml`: `lever/parts/`. A top-level line of `design.yaml` names it, `catalog: parts`; every command reads it. You edit no shipped
file and write no code; a shipped name is refused. `uv run mechsim validate <file>` checks it.

**A part** of a shipped type is that type's values with your datasheet's numbers. The file states no type:

```yaml
types: []
parts:
  - name: my_nema17
    type: stepper_behavioral
    tier: behavioral
    description: The lever's motor.
    source: example values; name your datasheet here
    values:
      mass: 0.35 kg
      step_angle: 1.8 deg
      holding_torque: 0.45 N*m
      rotor_inertia: 68 g*cm**2
      viscous_damping: 2e-3 N*m*s
      rated_current: 1.7 A
      max_voltage: 24 V
      phase_resistance: 1.65 ohm
      phase_inductance: 3.2 mH
    torque_speed_curve:
      - {speed: 0 rpm, torque: 0.45 N*m}
      - {speed: 300 rpm, torque: 0.40 N*m}
      - {speed: 900 rpm, torque: 0.25 N*m}
      - {speed: 1800 rpm, torque: 0.11 N*m}
```

In the design the motor is then `type: stepper_behavioral`, `part: my_nema17`. What a data sheet does not say:

| Value | What it does here | Take |
|---|---|---|
| Motor: `viscous_damping` | Calms the rotor about its step. No drag to add to the load: the reported torque and `torque_margin` leave it out. Twenty times too much made the lift lose steps | `2e-3 N*m*s` for a NEMA 17, `8e-3 N*m*s` for a NEMA 23 |
| Motor: the curve at 0 rpm | The curve must start there, at `holding_torque`. After its last point the motor gives nothing | `holding_torque` |
| Motor: `rotor_inertia` | More of it takes more torque to speed up, none at a steady speed | A motor of the same size |
| Belt: `stiffness` | Stretch is pull over stiffness, and the load rings on it | `100 N/mm` for a GT2 belt of 6 mm, less for a long one |
| Belt: `efficiency` | A moving motor needs the torque divided by it to lift; one that holds does not | `"0.95"` |
| Belt, gear: `damping_ratio` | How soon the ringing ends, nothing else; left out it is 0, and only the time step ends it | `"0.02"` |
| Motor: `rated_current`, `max_voltage`; belt: `max_tension`; `mass` | Nothing in a run. `validate` warns of a driver that gives less than `rated_current`, and of an override of one but the mass, which the report names. The curve holds for the voltage and current it was measured at | Those of the curve; what you know |

**A type** states what its parts must give, where it mounts, its pins, and what runs it. This one is a planetary gearbox:

```yaml
types:
  - name: planetary_gearbox
    version: 1.0.0
    category: transmission
    description: Planetary reduction; ratio is the input's angle over the output's.
    parameters:
      - {name: mass, dimension: "[mass]", minimum: 0 kg}
      - {name: ratio, dimension: dimensionless, minimum: "1", maximum: "100"}
      - {name: efficiency, dimension: dimensionless, minimum: "0.01", maximum: "1"}
      - {name: stiffness, dimension: "[mass] * [length] ** 2 / [time] ** 2 / [angle]", minimum: 0 N*m/rad}
      - {name: backlash, dimension: "[angle]", minimum: 0 rad, default: 0 rad}
      - {name: slip, dimension: dimensionless, minimum: "0", maximum: "1", default: "0"}
      - {name: self_locking, kind: flag, default: false}
      - {name: damping_ratio, dimension: dimensionless, minimum: "0", maximum: "1", default: "0"}
    tiers:
      - {name: rigid, parameters: [mass, ratio, efficiency, slip, self_locking]}
      - {name: compliant, parameters: [stiffness, backlash, damping_ratio]}
    mechanical:
      mass: {source: parameter, parameter: mass}
      mounts:
        - {name: input, kind: shaft, offset: [0 mm, 0 mm, 0 mm]}
        - {name: output, kind: clamp, offset: [0 mm, 0 mm, 0 mm]}
      shaft_axis: [0.0, 0.0, 1.0]
    electrical: {pins: []}
    ratings: {absolute_maximums: []}
    thermal: {held_constant: true, temperature: 298.15 K}
    transmission: gear_pair
    plugin: {cpp: gear_pair}
parts:
  - name: planetary_20to1
    type: planetary_gearbox
    tier: compliant
    description: Two stages, 20 to 1.
    source: example values; name your datasheet here
    values: {mass: 0.2 kg, ratio: "20", efficiency: "0.8", stiffness: 1500 N*m/rad, damping_ratio: "0.02"}
```

Nothing goes by a type's name, only by what its file says:

- **`plugin.cpp`** is the built-in that runs a motor, a driver, a sensor or another part with pins: copy the shipped type on it and
  change what differs. A type that lacks a value, a pin or a declaration its built-in needs is refused with what to add. For a
  transmission it is a label no run reads: write the same word as under `transmission`.
- **`transmission`** is how a transmission moves: `gear_pair` an angle per angle, `belt_pulley` and `lead_screw` a length per angle.
  Only a `lead_screw` can hold its load by itself: a gear, such as a worm, or a belt with `self_locking: true` is refused.
- **`senses`** is what a sensor can be put on, `targets`: `joint`, `body`, `payload`, `joint_reaction`; and which of `position`,
  `actuate_above` and `reversed` its component must give (`required`) or may give (`optional`). Left out, it is a joint and no field.
- **`acts_on: joint`** is a brake's: its component names the joint it holds.
- **`voltage_rating`** on a supply pin names the parameter with the voltage the part asks for. If that is the highest it takes,
  open the parameter's name with `max_`: `validate` then warns of more alone, and of any more, where else a tenth passes.
