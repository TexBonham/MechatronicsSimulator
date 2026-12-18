# M5-K5b: the K5 review's fixes

Round 8, milestone 5. K5 (`m5-k5.md`; `wip/08-k5` at 87568e7) converted CTL-010 and FW-051's timeout on Renode, put
G12 emulated in CI and printed CTL-015's pin differences. The stage review (Fable,
`/home/user/scratch-08-k5-review/review.md`; read it whole, probes `probe_ctl010.py` and `pins.py` beside it) accepts
with fixes, no blocker; the audit (Sonnet) found nothing. This brief closes the review's findings 1 to 10. The K4d and
R3 low items of the milestone 4 carry list are a later brief (K5c), not this one.

Agent: firmware-builder (Opus), fresh, in the existing worktree `/home/user/MechatronicsSimulator-08-k5` on
`wip/08-k5` (87568e7; K5's writer has finished; builds in `build/debug` and the firmware build directories are in
place; use `uv run --no-sync`). `MECHSIM_JOBS=2`, `-n 2` (four shared cores: A1 and E17 build beside you). The pinned
Renode: `MECHSIM_RENODE_PATH=/home/user/scratch-07-r1/renode/renode_1.17.1-portable/renode`; kill every Renode child
you start. Call cap 60; past 45 calls write a handoff note and stop at a clean commit. Commits on `wip/08-k5`, no
trailer, no push; check `git config user.name` gives Tex Bonham. Note for running Catch2 cases: `ctest -R` matches case
names, not tags.

## Fixes, in order

1. **`pins::BusImage::hold` (medium, a contract change for the owner).** One clause in FW-051's row (or CTL-036's):
   `BusImage::hold` is a test hook of the emulated runtime, set by no signal-layer path, unbound in Python and absent
   from the canonical payload text; a producer needs the binding and the canonical line (REC-028). No code change.
2. **The stale refusal text (medium).** `mechsim/testing/core_wiring.py:996-997` and its test
   `tests/unit/test_ctl_stubs.py:87`: the reason becomes that a stuck bus cannot be held for a write (Renode's
   controller completes a write in one call), so `bus_stuck` stays refused. ADR 0019: one sentence in decision 3's
   refusal list (lines 122-124) and in the round 7 amendment (line 215) that a held read is available through the
   target's hold flag (FW-051, M5-K5) and a write is why the window stays refused. ADR edits come back to the owner.
3. **The board-header check (low).** `tests/unit/test_ctl_stubs.py:123-126`: take every identifier directly followed
   by `(` in the comment-stripped header and require that set, less a short stated allow-list, to equal the four
   entry points; add the review's four missed forms (`MECHSIM_API void mechsim_board_attach(void *callback);`, the
   `__attribute__((weak))` form, `void (mechsim_board_attach)(void *callback);`, `#define MECHSIM_ON_IRQ(fn)
   mechsim_register(fn)`) to the parametrised cases, each caught.
4. **The shim check (low).** Add the POSIX timer calls (`timer_settime(`, `timer_create(`, `timerfd_create(`) and
   `<condition_variable>` to its pattern, each shown caught.
5. **G1 to G4's tick budget asserted (low).** `tests/acceptance/test_ctl_stubs.py:116-117`: a G1 to G4 emulated worst
   tick over `tick_budget_cycles()` is a failure, as G12's is; the tick-budget row (`docs/spec/fw.md:97`) says so.
6. **G12 ran to its end (low).** `tests/acceptance/test_ctl_stubs.py:167-169`: assert the run's end time against the
   case's duration (or the worst tick's period past the E-stop), so a run that ended early cannot pass the budget.
7. **INV-020's marker loop (low).** `tests/invariant/test_inv_stubs.py:269-273`: include CTL-022's run-twice test
   (`tests/invariant/test_ctl_stubs.py:141`). The audit noted that `test_inv_stubs.py` now imports an acceptance module:
   if the marker check can read the marker without importing it (collecting by node id, or reading the source), do
   that; otherwise leave it and say why.
8. **Stale comment (low).** `firmware/tests/test_board_stm32h7.cpp:2` points at the removed Python stub file.
9. **Missing marker (low).** `tests/unit/test_emulated_support.py:241` gets `@pytest.mark.req("FW-035")`.
10. **CTL-010's emulated case (low).** `core/controller/renode/tests/test_renode_runtime.cpp:316`: tick 20 periods
    from load before the first reset (the load-only evidence), or rename the case and reword the row to "after a
    reset, twice"; the first is preferred.
11. **Contract files.** `core/controller/CLAUDE.md` (`firmware_skipped_ticks()` beside `firmware_ticks()`,
    `BusImage::hold` to the target's flag bit 2 in the buses row, the two new cases in Tests), `core/kernel/CLAUDE.md`
    (`BusImage::hold`, emulated only, a test hook), `core/bindings/CLAUDE.md` (`hold` deliberately unbound and absent
    from the canonical text), `tests/CLAUDE.md` (`mode_text`/`mode_case` without a baseline line,
    `tick_budget_cycles`, G12 emulated under `renode`, CTL-010's static checks, the removed stub file). Contracts
    only.

## Run

While iterating: `uv run --no-sync pytest tests/unit/test_ctl_stubs.py tests/unit/test_emulated_support.py
tests/invariant -n 2 -q`; `cmake --build build/debug --target mechsim_controller_renode_tests` then
`ctest --test-dir build/debug -L renode -R "SysTick handler"` with `MECHSIM_RENODE_PATH` set. At the end, once each:
`MECHSIM_RENODE_PATH=... MECHSIM_REQUIRE_RENODE=1 uv run --no-sync pytest -m renode -n 2` (about 10 minutes) and
`uv run --no-sync pytest -n 2 -m "not long_run"`. `python3 tools/traceability.py --write`; ruff, `ruff format`;
clang-tidy on the C++ you touch.

## Report

Each fix done or not with its evidence (the four header forms caught, the timer calls caught, G1 to G4's worst ticks
against the budget, CTL-010's load-only count), test counts, commits, the ADR 0019 sentences for the owner.
