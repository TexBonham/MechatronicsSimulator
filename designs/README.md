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

There is no written guide yet; copy the nearest design above. Start from `pendulum/` for bodies and joints only, and from
`arm/` for motors, wiring and firmware. A motor needs all of these, or the run stops: a transmission from its shaft to
the joint it moves, a driver wired to its coils, a supply, and a `firmware` block whose target is built under
`firmware/`.

A design may live outside the repository as `<folder>/<name>/design.yaml`:

```sh
uv run mechsim validate <folder>/<name>/design.yaml
uv run mechsim run <case>.yaml --design <folder>/<name>/design.yaml --out <runs folder>
```

`validate` checks the file; some mistakes in wiring and firmware are found only when a case runs. A body's stated mass is all
it carries: components are not added to it, and the report names their masses.
