# Gate: reference tier (round 11, milestone 8)

Agent: reference-validator (Sonnet). Read-only; call cap 20. W-09: the reference tier is not re-run in the cloud container; read CI's output on
the landing head whose code is the gate head's (hashes and run ids in the prompt). Read specs and tests from
`/home/user/MechatronicsSimulator-10-coord`; build nothing. Scratch `/home/user/scratch-11-gate/` (create it; save logs there and grep; never print a
whole log). In a raw job log every line starts with a timestamp: do not anchor a grep.

1. C++ reference tier: the `cpp` workflow's Linux jobs (g++ and clang). Job ids from
   `gh api repos/TexBonham/MechatronicsSimulator/actions/runs/<run>/jobs`, logs from `gh api repos/TexBonham/MechatronicsSimulator/actions/jobs/<job>/logs`, printed
   values from the artifacts `ctest-logs-gcc` and `ctest-logs-clang`. Counts per preset and compiler, every failure, the total times.
2. Python reference tier: the `python` job's last step, the long tier, `python-cad`. Counts, every failure, every expected failure with its row.
3. Round 11's rows, measured against bound: the rated load (INT-039: rest, constant acceleration, rope, weld at one and ten steps a tick);
   SCO-033; E1's balance rows in `docs/spec/eng.md` (free fall under a slack rope, a caught mass, a chain); LIB-021's row for `end_effector` and `hook`.
   Say which only assert, with the asserted tolerance and its spec row (T4).
4. Emulated mode, the `renode` job: counts and times; a design's own firmware folder on the emulated chip; any skip is a failure there.
5. Determinism: INV-022's digests on Linux, INV-023, the run-twice tests. g++ against clang printed values: report only what differs from
   round 10's report of record.

Report per the agent's format: misses first with the spec row; then one line per printed case (ID, closed form, measured, tolerance, pass or
miss); counts and times per job; what was not checkable from the logs. Under 600 words.
