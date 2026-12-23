# Test cases

One folder per design: a file per case, `suite.yaml` for the order and the design, `baseline.yaml` for the results a later
run is compared with. Cases validate against `schemas/test_case.json`.

| Folder | Cases |
|---|---|
| `gantry/` | G1 to G16 |
| `arm/` | A1 to A9 |
| `four_bar/` | F1, F2: a release from rest, and from a given start pose over the rocker's full travel |
| `pendulum/` | P1, P2: period and damping |
| `cantilever_beam/`, `simple_beam/` | B1, B2: deflection |
| `rope_pendulum/`, `rope_spring/` | R1, S1: swing and settling |

```sh
uv run mechsim run test_cases/pendulum/P1_period.yaml
uv run mechsim suite test_cases/arm --out runs
```

The smallest case to copy is `pendulum/P1_period.yaml`. A design with firmware needs `controller_mode: native` or
`emulated` in its case.
