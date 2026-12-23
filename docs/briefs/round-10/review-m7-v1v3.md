# Review brief: landing 1 (M7-V1 CPU level, M7-V2 invariant rows, M7-V3 firmware and kernel rows)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Subject: `git -C
/home/user/MechatronicsSimulator-09-h1 diff 42411dc ee499ba` (branch `wip/10-land1`, checked out there detached, extension
built). Briefs of record: `docs/briefs/round-10/plan.md`, `m7-v2.md`, `m7-v3.md`. V1 had no separate brief: Decisions row 55,
REC-029 and INV-004 state it.

Use that worktree read-only: no edits, no commits, no `uv sync`. For a deliberate break, copy the files you need to
`/home/user/scratch-10-land1-review/`. `-n 2`; other agents share the four cores. Call cap 60. Every shell: `export
UV_SYSTEM_CERTS=1; unset UV_NATIVE_TLS`. Renode, where a test needs it:
`MECHSIM_RENODE_PATH=/home/user/scratch-07-r1/renode/renode_1.17.1-portable/renode`.

Most of this diff is tests, so the question for each is: **would it fail if the row were broken, and does it test the row's
whole sentence?** A converted row that still leaves part of its sentence untested, without saying so, is a finding.

## Check, in this order

1. **Product code.**
   - `firmware/cmake/include_check.cmake`: a small C scanner in CMake regular expressions. Try to get an include past it
     (splices, comments, literals, digraphs, trigraphs, `#include` through a macro, `#include_next`, `#import`,
     `__has_include`, `_Pragma`, CR LF, brackets and semicolons, which CMake treats as list syntax, a file with no final
     newline, a symlink, odd suffixes), and to make it refuse legal code.
   - `core/kernel/src/physics_party.cpp` (non-finite drift) and the E-stop window refusal in
     `mechsim/testing/core_wiring.py`: is any legal case now refused (a window starting before 0, open-ended, exactly one
     step long, a case whose rates change)?
   - `mechsim/record/cpu.py`: the level is read from the C library's own view, not the processor's. Check the glibc struct
     and CPUID leaf use, what happens on musl, on a non-x86 machine and when a symbol is missing (absent, never wrong), and
     that no run fails because the level is unknown. An archive written before this change still opens.
2. **Invariant tests (V2), one by one** against `docs/spec/inv.md`. For INV-001, INV-002, INV-004, INV-007, INV-008,
   INV-015 and INV-019 try one break the author did not list. Exemption lists: is each entry needed, and does any hide a
   real case? The two rows that do not hold (INV-003, INV-006) stay strict expected failures here and are fixed by brief
   M7-V5: is the failing part stated narrowly enough that the rest of the row is really tested?
3. **Firmware and kernel tests (V3)** against `docs/spec/fw.md` and `ker.md`, the same way. FW-008 and KER-023 carry
   proposed wording for the owner: is it right, and is it what the code does?
4. **V1's tolerances** (`tests/reference/spec_tolerances.py`, `tests/invariant/test_spec_tolerances.py`): pick five and
   follow each from spec cell to assertion. Was any bound loosened?
5. **Test cost.** V2 adds about 1,900 s to `python-long`. Is anything there repeated for no gain?

Run once: `uv run --no-sync pytest tests/invariant tests/unit/test_record_cpu.py tests/unit/test_kernel_schedule.py -m "not
long_run" -n 2 -q`, unless a check above already did.

## Report

Verdict (accept, accept with fixes, reject), then findings by severity with file:line, evidence and the fix, what you
probed that held, and what you did not check. Write the full text to `/home/user/scratch-10-land1-review/review.md` as well.
