# Gate: reference tier (round 9, milestone 6)

Agent: reference-validator (Sonnet). Read-only; call cap 20. W-09: the reference tier is not re-run in the cloud
container; you read CI's output on the landing head whose code is the gate head's (the coordinator gives the hashes in
the prompt). Read specs and tests from `/home/user/MechatronicsSimulator-09-coord`; build nothing. Scratch
`/home/user/scratch-09-gate/` (create it; save logs there and grep; never print a whole log). In a raw job log every line
starts with a timestamp: do not anchor a grep on an ID.

1. C++ reference tier: the `cpp` workflow's Linux jobs (g++ and clang). Job ids from
   `gh api repos/TexBonham/MechatronicsSimulator/actions/runs/<run>/jobs`, logs from
   `gh api repos/TexBonham/MechatronicsSimulator/actions/jobs/<job>/logs`, the printed values from the artifacts
   `ctest-logs-gcc` and `ctest-logs-clang`. Counts per preset and compiler, every failure, the total times.
2. Python reference tier: the `python` job's last step, the long tier, `python-cad`. Counts, every failure.
3. Printed values of round 9's rows, measured against bound: PHY-039's m_eff closed forms (printed by name since R1); the
   STEP rows in the `python-cad` job (DES-018, DES-019, BLD-044); FW-062's two back-off cases (ARM_LIMIT_FW062,
   ARM_STOP_FW062); TST-052's fixed payload against m g if printed; BLD-019's calibration if printed. Say which only
   assert, with the asserted tolerance and its spec row (T4).
4. Emulated mode, the `renode` job: counts and times; the ` CTL-015 ` and ` CTL-022 ` lines; FW-070's worst path against
   5120 (an instruction count, not the silicon's time); any skip is a failure there. A CTL-015 line that says OPEN
   FINDING is one: report it as open, not as a pass and not as a new miss.
5. Determinism: INV-022's digests on Linux-gcc and Windows-msvc (with the CPU the warning names, if the value is not
   stored yet), INV-023's tests, the run-twice tests. g++ against clang printed values: compare against
   `docs/briefs/round-09/report-r1.md` and report only what is new.

Report per the agent's format: misses first with the spec row; then one line per printed case (ID, closed form, measured,
tolerance, pass or miss); counts and times per job; what was not checkable from the logs. Under 600 words.
