# Gate: invariant audit (round 7, milestone 4, Opus per W-01)

Agent: invariant-auditor, model Opus (the gate overrides the frontmatter). Read-only; call cap 20. Checkout
`/home/user/MechatronicsSimulator` on `round/07-milestone-4` at the gate head `ab1a629`; the diff is the whole round,
`git diff cba35e0 ab1a629` (cba35e0 is main after round 6's PR, the round's cut). Use `git diff --stat` and read by area; do
not read the whole diff.

Audit against the nine invariants and R-18, with emphasis on what round 7 added:
- 1 (the controller never sees true state): the serial buses (K1 to K3: register images, the I2C and SPI peripheral modes
  in the signal layer, the HX711 frame), the IMU and the anti-sway policy (K4 to K4c: the firmware reads only the
  gyroscope's registers), emulated mode's route 2 (R2c: the overlay models fed from the signal layer's images, never from
  physics state).
- 2 (nothing design-specific in code): `core/**`, `mechsim/**`; the chip-specific constants in
  `mechsim/testing/core_wiring.py` (Renode peripheral names, the H7 machine and vector offset, the `MECHSIM_H7_*`
  settings: flagged at R2's review as against invariant 3 for a second chip; say whether milestone 4 records it); the
  gantry's notch and offset limit only under `firmware/app/gantry/`.
- 3 (every YAML validates; SI inside): `chips/stm32h7/`, the run configuration's `controller.renode` and
  `physics.integrator`/`physics.rho_inf` fields, `designs/gantry/design.yaml`'s new events, the catalog's IMU offsets;
  schemas regenerated.
- 4 (determinism; Decisions row 55): run-twice in both modes (CTL-022 emulated, the invariant tier native), Renode's seed
  from the run seed, the canonical digest's serial and pin fields (rulings 20, REC-028); run the invariant tier's run-twice
  test once.
- 5 (engines and emulators behind adapters): the vendored External Control client and its two local patches included only
  by `core/controller/renode/src/` (`tools/check_imports.py` INCLUDE_RULES); `python3 tools/check_imports.py`.
- 6 (tiers additive): the second-order tier selected per run, the default tier bit-identical where the rows say so (E12c:
  G1's numeric datasets and P1's archive against the parent).
- 7 (failures are errors): emulator faults (CTL-019, CTL-034: lost connection, reply timeout, a period without a firmware
  tick), the tier's refusals (rope transitions, carried joints on moving parents, the gravity-mode bound), the bus
  contract errors (CTL-025).
- 8 (board interface the only coupling): header 3.0, the H7 board layer under `firmware/board/stm32h7/`, the probe image;
  9 (core headless).
Run the traceability test, the schema-validity invariant test and the import-boundary test once each
(`uv run pytest tests/invariant -q -n 2`, one call). Report findings by `file:line`, severity, invariant or row; then one
line per invariant: holds, or the finding numbers. Under 600 words.
