# mechsim/testing: history

## 2026-12-18: round 8 close sweep (wip/08-sweep)

- Labels removed: `(E9)` on the efficiency record line; `brief M5-E17b` on the joint places offset line (BLD-035 stays).

## Round 6 close (2026-12-10)

- Moved from `CLAUDE.md`: brief I1 reference (provenance only).
- Moved from `CLAUDE.md`: brief I2 reference (provenance only).
- Moved from `CLAUDE.md`: brief M3-X2i reference (provenance only).

## Round 5 (2026-11-16): round-close sweep

- Moved from `CLAUDE.md` (integrity wiring not yet built):
> (none until I1)

- Moved from `CLAUDE.md` (retired bridge baselines):
> (none now; the fixed bridge baselines keep `-mujoco`)

## 2026-11-05: Round 3 (milestone 1) close sweep

- Runner paragraph: "The real driver, builder, archiver and reader are wired at integration" removed. Stale:
  `core_driver.py` (`CoreDriver`, `RecordingView`, `RecordArchiver`, `RecordArchiveReader`) and `core_wiring.py`
  are in place. The test-fake pointer stays in the contract.
