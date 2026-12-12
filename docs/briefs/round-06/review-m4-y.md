# Review: M4-Y (Python slow path; signal-layer tier additivity)

Reviewer: Fable (general-purpose), read-only. Review from the spec and the diff only, never the writer's summary.
Commit 4cd5b16 on `wip/06-y` in `/home/user/MechatronicsSimulator-06-y` (`git show --stat HEAD`; its parent is
the static start commit db34665, not under review). The brief:
`/home/user/MechatronicsSimulator/docs/briefs/round-06/m4-y.md`. Spec rows LIB-009, KER-019, SIG-030, SIG-031
and the notes the diff adds (`docs/spec/lib.md`, `ker.md`, `sig.md`), ADR 0005 (plugin tiers), invariants 1, 4,
5, 6. Call cap 30. Change nothing; scratch under `/home/user/scratch-06-y-review/`; the worktree's environment
is built (`uv run ...` there; no rebuild, no full suite).

Check, with file:line and severity (blocker, major, minor):
1. Resolution (LIB-009): `plugin.cpp` wins, `plugin.python` alone is the slow path, both with
   `signals.slow_path` naming the type selects Python; every error case is a validation error before any step,
   naming type, module path and cause (unknown module, import error raised inside the module, not a
   `SignalComponent` subclass, a missing method, a name in `signals.slow_path` that no instance uses or that has
   no Python plugin). Importing a user module by name runs user code: is that stated, and is the import confined
   to the run (no import at `validate` of an unrelated design)? The writer put the instantiation in
   `core_wiring.py` and the field through `schema.py`, `runner.py`, `driver.py`, `record/archive.py`,
   `reader.py`: minimal, and consistent with how `physics.adapter` and `physics.static_start` are recorded
   (run identity, archive attribute, the run id rule of TST-040)?
2. Same interface (KER-019, SIG-030, invariant 1). The binding changes in `core/bindings/src/bind_signals.cpp`
   (notes, joint drives, the noise generator reachable from Python): does a Python component get exactly what a
   C++ one gets and nothing more (no physics state, no kernel handle); are the noise draws the kernel's own
   seeded stream (one generator, not a copy that advances separately); GIL and lifetime rules respected
   (`core/bindings/CLAUDE.md`)? The three counterparts in `mechsim/library/slow_path/sensors.py`: read each
   against its spec row, not against the C++: is any of them a transliteration whose agreement proves only that
   it was copied (compare with the row's formula; the writer added an "Operation order" note to `sig.md`,
   including that the load cell rounds halves away from zero: is that what the C++ built-in does and what the
   row said before, or did the row change to match the code)? The bit-identity evidence: G1 with the slow path,
   95 data sets identical: reproduce it once for one component (`uv run mechsim run ... --set
   signals.slow_path=...` or the test), and say what the test would catch (does a deliberately wrong Python
   component fail it: try one in scratch).
3. SIG-031 and the product change. The writer found that a part at a lower tier that also listed a higher tier's
   values changed the lower tier's results, and now builds components from their part's tier only
   (`tier_parameters`). (a) Is the fix right and minimal; where is the rule stated (R-18)? (b) Does it change any
   shipped result: which catalog parts or design instances list values of a tier above the one they select
   (`designs/`, `mechsim/library/catalog/`)? If any does, the baselines move: say which cases. (c) The invariant
   test enumerates the catalog: would a type added later be covered; is "selecting the higher tier changes only
   what its row says it adds" asserted or only the lower-tier identity? (d) Three higher tiers are accepted in
   data and have no effect (power_supply resistive, step_dir_driver timing, stepper electrical): accepted
   silently is against invariant 7's spirit: is there a report line or a validation note, and what should the
   rule be (the writer recorded it in a `sig.md` note)?
4. KER-019: the Python party test: same order and times as a C++ party at two unequal rates; a Python exception
   surfaces as the kernel's party fault with time and cause; registration after `start()` refused.
5. Determinism (invariant 4) on the slow path; the cost line in the run's report (which components run in
   Python and how many per-tick calls); the measured cost (17 to 27 microseconds per component per tick against
   at most 1.9 for C++) in the row.
6. Catalog YAML edits (`plugin.python` lines on four types): schema-valid, no behaviour change on the default
   path; import rules (`python3 tools/check_imports.py`): `mechsim/library/slow_path/` inside the boundary
   (does `mechsim/library/` importing `mechsim._core` respect invariant 5 and `tools/CLAUDE.md`?).

Report: verdict (accept, accept with fixes, reject), findings in the order above with what a fix must do. Under
450 words.
