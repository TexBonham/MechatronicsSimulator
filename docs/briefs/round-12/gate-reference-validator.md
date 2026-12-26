# Gate: reference tier (round 12, milestone 9)

Agent: reference-validator (Sonnet). Read-only; call cap 20. W-09: the reference tier is not re-run in the cloud container; read CI's output on the gate head (hash and run ids in the prompt). Read specs and tests from `/home/user/MechatronicsSimulator-10-b1`; build nothing. Scratch `/home/user/scratch-12-gate/` (create it; save logs there and grep; never print a whole log). In a raw job log every line starts with a timestamp: do not anchor a grep.

1. C++ reference tier: the `cpp` workflow's Linux jobs (g++ and clang). Job ids from `gh api repos/TexBonham/MechatronicsSimulator/actions/runs/<run>/jobs`, logs from `gh api repos/TexBonham/MechatronicsSimulator/actions/jobs/<job>/logs`, printed values from the artifacts `ctest-logs-gcc` and `ctest-logs-clang`. Counts per preset and compiler, every failure, the total times.
2. Python reference tier: the `python` job's last step, the long tier, `python-cad`. Counts, every failure, every expected failure with its row.
3. Round 12's rows, measured against bound: ENG-047's recorded forces (weld, contact, drag, the rope snap on the applied force) and the rope's energy limit; ENG-013's readers; ENG-052's radius against 60 digits; ENG-054's start on a stiff wire; the impact check's rise time; BLD-048's weight at rest; TST-031's turntable and the jib (ACC-055, ACC-056). Say which only assert, with the asserted tolerance and its spec row (T4).
4. Emulated mode, the `renode` job: counts and times, the turntable on the emulated chip; any skip is a failure there.
5. Determinism: INV-022's digests on Linux, INV-023, the run-twice tests. g++ against clang printed values: report only what differs from round 11's report of record.

Report per the agent's format: misses first with the spec row; then one line per printed case (ID, closed form, measured, tolerance, pass or miss); counts and times per job; what was not checkable from the logs. Under 600 words.
