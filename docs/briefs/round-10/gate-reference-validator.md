# Gate: reference tier (round 10, milestone 7)

Agent: reference-validator (Sonnet). Read-only; call cap 20. W-09: the reference tier is not re-run in the cloud container;
read CI's output on the landing head whose code is the gate head's (hashes and run ids in the prompt). Read specs and tests
from `/home/user/MechatronicsSimulator-10-coord`; build nothing. Scratch `/home/user/scratch-10-gate/` (create it; save
logs there and grep; never print a whole log). In a raw job log every line starts with a timestamp: do not anchor a grep.

1. C++ reference tier: the `cpp` workflow's Linux jobs (g++ and clang). Job ids from
   `gh api repos/TexBonham/MechatronicsSimulator/actions/runs/<run>/jobs`, logs from
   `gh api repos/TexBonham/MechatronicsSimulator/actions/jobs/<job>/logs`, printed values from the artifacts
   `ctest-logs-gcc` and `ctest-logs-clang`. Counts per preset and compiler, every failure, the total times.
2. Python reference tier: the `python` job's last step, the long tier, `python-cad`. Counts, every failure, every expected
   failure with its row.
3. Round 10's rows, measured against bound: the four-bar's angles and energy (ACC and BLD-004, DES-056, DES-057); joint
   backlash (ENG-015, PHY-040, BLD-046); the shipped types' reference tests (LIB-021's tolerance row); LIB-022's table at
   every speed; ENG-029's timing step (engine factor and whole run per case; name the machine the log names); TST-052 with
   a brake. Say which only assert, with the asserted tolerance and its spec row (T4).
4. Emulated mode, the `renode` job: counts and times; CTL-015, CTL-022, FW-070 against 5120; any skip is a failure there.
5. Determinism: INV-022's digests on Linux and Windows, INV-023, the run-twice tests, REC-029's level and warnings. g++
   against clang printed values: report only what differs from `docs/briefs/round-09/report-r1.md`.

Report per the agent's format: misses first with the spec row; then one line per printed case (ID, closed form, measured,
tolerance, pass or miss); counts and times per job; what was not checkable from the logs. Under 600 words.
