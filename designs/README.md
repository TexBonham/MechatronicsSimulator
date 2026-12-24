# Designs

One folder per design: `design.yaml`, and `integrity.yaml` where the design runs structural checks. Every file validates
against `schemas/design.json`.

| Design | What it shows |
|---|---|
| `gantry/` | The reference design: three belt axes, a rope with a load, sensors, safety circuit, firmware |
| `arm/` | The second design: two geared joints with brakes, encoders, a home switch each, firmware |
| `four_bar/` | A closed loop (`closures`), no motor |
| `pendulum/` | The smallest design: one body on one joint |
| `cantilever_beam/`, `simple_beam/` | A flexible member against beam theory |
| `rope_pendulum/`, `rope_spring/` | A rope against its closed forms |

## Starting a design

`GUIDE.md` takes you from an empty folder to a scored run of one motorised joint, with every file in full and a table of
common mistakes; `tests/fixtures/lift/` is a whole machine made from it, a belt lift with parts of its own. Then copy the nearest design above: `pendulum/` for bodies and joints only, `arm/` for motors, sensors, a
safety circuit and firmware.

A design may live outside the repository as `<folder>/<name>/design.yaml`:

```sh
uv run mechsim validate <folder>/<name>/design.yaml
uv run mechsim run <case>.yaml --design <folder>/<name>/design.yaml --out <runs folder>
```

`validate` names what a run would refuse of the design before it starts; what only the compiler, the emulator or the machine in
motion can show, the run says (DES-058). Its firmware lies beside it, in the folder that
`firmware.application` names. A case of such a design is checked with
`mechsim validate <case>.yaml --design <folder>/<name>/design.yaml`. A body's stated mass is all it carries: components
are not added to it, and the report names their masses.
