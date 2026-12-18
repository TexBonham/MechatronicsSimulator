# M4-K3b: K3's item 5 (the gantry baseline regenerated once), the whole-run determinism check with bus corruption

K3 (`docs/briefs/round-07/m4-k3.md`; read it in full) did items 1 to 4 and 6 in c6cd0b1 on `wip/07-k3`: the gantry on the
H7 (ruling 12), the LSM6DSO on I2C1 at 0x6A with a pipelined 12-byte read each tick (FW-060), the load amplifier on HX711
frame channel 0 at 80 samples per second with 429497 counts per kilogram (FW-061), the builder's bus and frame defines
in `channels.h` (BLD-043). It stopped before item 5 on the coordinator's word, because the group review's fix round K2c
changes how a frame word is formed (through the amplifier's gain and offset). The coordinator has merged landing 3 (K2c
and R1c) into `wip/07-k3` (36012d4). K3's trial run before that merge: 99 entries, none added or removed, no status
changed, G6 `lift_stopped` 209.06 mm at 12.086 s to 210.16 mm at 12.097 s, G6 `set_down` in the eighth digit.

Agent: module-writer (Opus), FRESH (K3's transcript is long; this brief is the handoff), in the worktree
`/home/user/MechatronicsSimulator-07-k3` on `wip/07-k3` (tip 36012d4). Read first: this brief; K3's brief;
`test_cases/gantry/README.md` (K3's G6 note); `mechsim/testing/CLAUDE.md` (the baseline writer); `tests/CLAUDE.md`; the
gantry design's `imu`, `load_amp` and bus and frame bindings. Call cap 80. One commit "M4-K3b: the gantry baseline on the
buses; run-twice with bus corruption", no trailer, no push; author the configured identity (check `git config
user.name` gives Tex Bonham).

## Ruling 16 (round 7, coordinator, planned default; flagged to the owner)

G6's 21.1 cm bound stays: no bound is loosened without the owner. K3's worst-case derivation with the 80 Hz frame
channel gives 21.25 cm, the run measures 210.16 mm (or what the merged head gives). Record in
`test_cases/gantry/README.md` and the case's note: the measured value, the worst case, that the bound is no longer
guaranteed over every conversion phase, and the owner's and the gantry team's options (a wider bound from the new
derivation, or a faster load path). If the merged head's run fails G6, stop and report before regenerating.

## Items

1. The merged head first: extension sync (`tools/locked_build.sh run uv sync`), firmware host build and
   `ctest --preset host`, `firmware_include_check`, the `stm32h7` preset with 0 warnings.
2. The whole unit and invariant tiers once (`uv run pytest tests/unit tests/invariant -q -n 4`): K3 fixed nine stale
   expectations and reran only those files; K2c's changes are now under them too. Fix what fails, citing why.
3. The acceptance tier once (`uv run pytest tests/acceptance -q -n 4`, with a timeout of at least 150 minutes: K3's
   90-minute limit stopped it on a loaded machine; another writer shares the machine).
4. The baseline regenerated once, canonically (`baseline_text(load_baseline(path))` after the suite's writer), every
   moved entry listed with its cause (the frame word through the amplifier's offset since K2c; the frame channel's
   sampling and one-tick delay; the IMU's mass on the hook if modelled; the pin move none), and the design and archive
   hashes noted as all changed by the design edit.
5. Whole-run determinism on the first bus-bound design (the group review's open item; invariant 4): one gantry case
   (the shortest that runs the IMU's reads) run twice through the runner with a `bus_corrupt` fault on the IMU in a
   window of at least 100 ticks, identical recordings (archive bytes or the recording's hash, as the invariant tier's
   run-twice test compares); and with a second window, that the two windows' corrupted bytes differ (K2c keyed the seed
   per window). A test in `tests/invariant/` citing INV-004 or the run-twice row and SIG-041.
6. Measure, on that case and on G12: the archive size and the run's wall time against the round head without buses
   (the group review: one `bus_transaction` event per transaction, over 1000 a second). Report; if the archive grows by
   more than half, say so for the owner (the facade and the browser client replay archives).

## Commands

As listed in the items; filtered while fixing: the files that fail. Before the commit: ruff, format, mypy,
`python3 tools/check_imports.py`, `python3 tools/traceability.py`.

## Report

The merged head's checks; the tiers' counts and any fixes; the moved baseline entries with causes; G6's numbers under
ruling 16; the determinism test; the archive size and time measurements; the commit.
