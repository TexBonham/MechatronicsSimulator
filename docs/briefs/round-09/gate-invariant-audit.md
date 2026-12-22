# Gate: invariant audit (round 9, milestone 6, Opus per W-01)

Agent: invariant-auditor, model Opus (the gate overrides the frontmatter). Read-only; call cap 20. Worktree
`/home/user/MechatronicsSimulator-09-coord` on `round/09-milestone-6`; the gate head and the diff's base (7bf7930, main
after PR 10) are in the prompt. Use `git diff --stat` and read by area; do not read the whole diff.

Audit against the nine invariants and R-18, with emphasis on what round 9 added:
- 2 (nothing design-specific in code): H1's move of the H7's facts into `chips/stm32h7/chip.yaml`; what is left in
  Python and C++ (the queue lists the C++ assumptions as carried); no arm or gantry name in `mechsim/` or `core/`.
- 3 (every YAML validates; SI inside, units explicit in files): the chip schema's `emulation` block (DES-052), the hull
  entry `{file, sha256}` with its unit line (DES-019, BLD-044), `fixed_payloads` (TST-052); schemas regenerated.
- 4 (determinism; Decisions row 55): INV-022's digests, INV-023 (every kernel gives one digest) and its stated gaps
  (libm without FMA or AVX2, `eigvals` into text only, Eigen's LLT from size 32). Is anything numeric on a run's path
  still kernel-dependent and unstated? Grep `mechsim/` for `@`, `np.dot`, `linalg`, `einsum`, `scipy`.
- 5 (engines and emulators behind adapters): `core/structure` and its binding cross as plain numbers; run
  `python3 tools/check_imports.py`.
- 7 (failures are errors): the emulated binding refused off its line (CTL-039), hull hash and unit refusals,
  `CoreNotBuiltError` in validate (INT-038), the rank-deficient constraint block, rx_overflow's cut line, a stuck home
  switch ending in homing_failed (FW-062).
- 8 (board interface the only coupling): the arm firmware's includes. 1, 6 and 9 as touched.
- T4 and R-18: no tolerance changed in a test without its spec row; behaviour changes carry their spec edits.
Run the invariant tier once (`uv run --no-sync pytest tests/invariant -q -n 2`). Report findings by `file:line`,
severity, invariant or row; then one line per invariant: holds, or the finding numbers. Under 600 words.
