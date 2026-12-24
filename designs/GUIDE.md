# From an empty folder to a scored run

One motor turns one lever by a quarter turn. You write four files and one line, all below in full; they run as they stand,
and `tests/unit/test_design_guide.py` runs them on every change. Set the repository up first (`README.md`); commands are given from its folder.

| File | What it holds |
|---|---|
| `designs/lever/design.yaml` | The machine: bodies, joints, parts, wires, pins |
| `firmware/app/lever/lever.c` | The controller |
| `firmware/app/lever/channels.h` | The pin numbers, generated from the design |
| `test_cases/lever/L1.yaml` | What to run and what counts as a pass |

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

- **Its state.** `status: draft` is a machine still in work; a `release` may leave no value open. `source_hash` is the commit the
  numbers were taken from, or `unset`.
- **Bodies and joints.** A tree from `world`: each body hangs on its parent by one joint. `position` is in the parent's frame,
  a shape's in its own body's. Bodies may not overlap.
- **Parts.** `type` says what a component is and `part` which one. One file per type under `mechsim/library/catalog/`: its pins and
  mounts, its parts and their values. A part's value can be set for one component under `overrides`, as the logic supply does.
  Materials are under `mechsim/materials/data/`.
- **Wires.** `wiring` joins pins, an output to an input. A rail then lists who draws from it; the list and the wires must agree.
- **Pins.** A pin the controller drives or reads is a signal of its component, named `<component>.<pin>`: `consumes` when the
  component reads it, `emits` when the controller does. `pin_bindings` puts it on a pin of the chip; `chips/stm32h7/chip.yaml` lists
  which pin has which mode. Take the digital pins in order from `PJ0` (outputs) and `PF0` (inputs).

`designs/lever/design.yaml`:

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
  chip: stm32h7
  tick_rate: 1 kHz
  state_codes: {1: turning, 2: done}
```

## The firmware

C11, four functions. The simulator calls `mechsim_app_init` once and `mechsim_app_tick` at every control tick, with the inputs
latched and the outputs zeroed: what a tick does not write is 0 for that tick. The other two say how the code was built.
`board_interface/mechsim_board.h` holds the inputs and outputs, and is all the code may include beside its own headers and those C
provides without a library (`stdint.h` and the like).

`state_code` is what the case and the report call the controller's state; the design's `state_codes` names each value, the one at
power on included.

A quarter turn: the motor makes 200 full steps a turn, the driver divides each by 16, the motor turns 20 times for one turn of
the lever, so 200 x 16 x 20 = 64000 pulses a turn and 16000 a quarter. At 8 pulses a tick that takes 2 s. A heavier machine needs a
ramp; `firmware/app/arm/arm.c` has one.

`firmware/app/lever/lever.c`:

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

The build finds it by one line you add to `firmware/CMakeLists.txt`, after the other designs' lines. This step edits a file of the
repository, the one file of the machine that is not its own. The name is `mechsim_fw_` and the design's name:

```cmake
mechsim_fw_add_app(mechsim_fw_lever ${MECHSIM_FW_APP_ROOT}/lever/lever.c)
```

`channels.h` gives each bound signal its number, `MECHSIM_CH_<COMPONENT>_<PIN>`. Write it with this, saved as `channels.py` and run with
`uv run python channels.py`, and again whenever `pin_bindings` change:

```python
from pathlib import Path

from mechsim.builder import build
from mechsim.design.schema import design_materials, load_design
from mechsim.library.registry import default_registry

design = load_design(Path("designs/lever/design.yaml"))
header = build(design, default_registry(), design_materials(design)).chip.channels_header
Path("firmware/app/lever/channels.h").write_text(header, encoding="utf-8")
```

Firmware lives in this repository's `firmware/` folder today: `firmware.path` is relative to the repository and cannot leave it. The
design and its cases may lie elsewhere as `<folder>/<name>/design.yaml`; `validate`, `run` and `suite` then take `--design` with that file.

## Sensors and other inputs

The lever reads nothing. `designs/arm/design.yaml` has an encoder, a switch and a brake for each of its two joints, and
`firmware/app/arm/arm.c` reads them; `designs/gantry/design.yaml` has the ones for joints that slide.

- **What it reads.** A sensor names its joint under `senses`: `incremental_encoder` and `rotary_limit_switch` for a joint that turns,
  `linear_encoder` and `limit_switch` for one that slides. A switch adds the `position` where it changes and `actuate_above`, the side
  on which it is pressed. A `brake` names the joint it holds under `acts_on`: a motor's shaft joint, not the geared one.
- **Its signals.** What a sensor sends has `direction: emits`. An encoder's two channels go on two pins that count, in mode
  `counter_input`, `channel_a` first: `PA15` and `PB3`, `PA6` and `PA7`, `PB6` and `PB7`, or `PH10` and `PH11`. A switch goes on a level
  pin, `digital_input`. The pins that make pulses, `pulse_output`, are `PK0` to `PK7`: a driver's `step`.
- **In the firmware.** `inputs->digital_in[<channel>]` is the switch's level. `inputs->counter_delta[<channel>]` is what the channel
  counted in the tick just ended: add up both channels, tick after tick, for the position. The arm's encoder counts 2400 a turn.

## The case

What to run, for how long, and what counts as a pass. `controller_mode: native` runs the firmware on your computer. The criteria read
recorded series: `joint:<joint>.position`, `pose:<body>.x`, `signal:<component>.<pin>` and more; the cases under `test_cases/` show most.

`test_cases/lever/L1.yaml`:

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

## Check, run, read

```sh
uv run mechsim validate designs/lever/design.yaml test_cases/lever/L1.yaml
uv run mechsim run test_cases/lever/L1.yaml --out runs
```

`validate` runs nothing and names every mistake it finds at once. `run` builds the firmware (CMake and your
C compiler), simulates and prints the report: what the simulator approximated, then one line per criterion with the measured
value and its limit. It ends with 0 for a pass, 1 for a
fail, 2 when the case could not run. The archive `runs/L1-seed1.h5` holds every recorded series.

When a case passes and the numbers are right, keep them. The first command writes a baseline, the second runs the folder's cases
again and says what changed against it:

```sh
uv run mechsim suite test_cases/lever --out runs --write-baseline test_cases/lever/baseline.yaml
uv run mechsim suite test_cases/lever --out runs
```

A baseline is not written when the design is what kept a case from running.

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
| `firmware.path: 'myfw' is no folder` | The firmware tree is not there | The folder that holds `CMakeLists.txt`; the shipped one is `firmware` |
| `firmware: 'firmware/CMakeLists.txt' builds no application for design 'lever'` | The line in `CMakeLists.txt` is missing, or names another design | The `mechsim_fw_add_app` line above |

## What is not simulated

- **A component weighs nothing in the motion.** Its mass is not added to the body it is mounted on; the report names it. State
  a body's `mass_properties` with the parts included where it matters.
- **Wires are ideal, and half a mistake can pass.** A motor runs with one of its two coils wired, and an encoder without power
  still counts. `validate` does not name these.
- **Native firmware takes no time.** A tick is over the moment it starts. `controller_mode: emulated` runs the target's own code on an
  emulated chip.
- **Bodies are rigid** unless the design makes one flexible, and parts stay at one temperature.

## Parts and types of your own

A part or a component type of your own is a catalog file like those under `mechsim/library/catalog/`, in a folder of your own. You
edit no shipped file and write no code. `uv run mechsim validate <file>` checks it.

The design will name the folder (brief C1). Until then a run takes it from Python only: `core_services(designs, load_registry(CATALOG_DIR, folder))`.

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

In the design the motor is then `type: stepper_behavioral`, `part: my_nema17`.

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
    tiers:
      - {name: rigid, parameters: [mass, ratio, efficiency, slip, self_locking]}
      - {name: compliant, parameters: [stiffness, backlash]}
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
    values: {mass: 0.2 kg, ratio: "20", efficiency: "0.8", stiffness: 1500 N*m/rad}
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
