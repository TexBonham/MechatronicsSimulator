# LIB-008: a user's copy of a shipped type (for the owner's ruling)

LIB-008 says a built-in and a user-added component type go through one interface. Measured in brief M7-V4's fix round
(`tests/unit/test_library_user_copies.py`): every shipped type copied under a user's name, same plugin and values, and run.
20 of 24 are refused, each with an error; none gives a wrong result. The stage review confirmed the count and the catalog and
transmission kinds from the code.

| Refused because | Types | Where the code names the type | What it would take |
|---|---|---|---|
| The part is looked up in the shipped catalog, not the run's | `bearing`, `rope` with a payload on it, `fastener_grade` | `mechsim/integrity/inputs.py`, `integrity/tier1.py`, `integrity/checks/fastener.py`, `testing/core_driver.py` (two places), the grade by name in `library/registry.py` | Pass the run's catalog at those places, look grades up by category. Small; a defect more than a design question |
| No signal-layer model | `estop_relay`, `load_cell_amplifier`, `power_supply`, `step_dir_driver`, `stepper_behavioral`, `uart_link`, `watchdog`; `load_cell`, `serial_imu`, `brake` after the design loads | `mechsim/testing/core_wiring.py` (`component_parameters` and about ten more comparisons); silently: `builder/wiring.py` (a user's UART link left out of the operator links), `testing/runner.py` (a user's stepper left out of the motor-sizing scores) | Look the model up by the C++ built-in the type declares (`plugin.cpp`), as limit switches already do. About 20 comparisons; one small brief |
| The design does not load | `limit_switch`, `rotary_limit_switch`, `load_cell`, `serial_imu`, `brake`; both encoders only with `reversed` set | `mechsim/design/schema.py` (`SENSES_FIELDS`, `SENSES_REQUIRED`, `SENSES_TARGETS`, `ACTS_ON_TYPES`) | The type declares in its catalog entry what it senses and acts on. A catalog format change: one schema brief, seven catalog files, DES-043's text |
| No neutral transmission model | `belt_pulley`, `gear_pair`, `lead_screw` | `mechsim/builder/physics.py`, `mechsim/physics/neutral.py`, `mechsim/testing/core_driver.py`, `mechsim/facade/files.py` | The type declares which of the three neutral forms it is (belt and screw a length per angle, the gear a ratio). Small to medium. A new ratio law would need an engine element and is not part of this |

Related, from the stage review: a user's catalog file cannot add a **part** of a shipped type (their own motor, belt or
bearing) either. A file must state at least one type, and a part of a type from another file is refused. This is the
commoner need of the two and is separate from the table.

A copy of `flexible_beam` and of the encoders without `reversed` runs the same. `end_effector`, `hook` and `payload` show
nothing, because no run reads them.
