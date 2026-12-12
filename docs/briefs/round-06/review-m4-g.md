# Review: M4-G (imports through the facade; the facade's load case)

Reviewer: Fable (general-purpose), read-only. Review from the spec and the diff only, never the writer's summary.
The commit under review is the tip of `wip/06-g` in `/home/user/MechatronicsSimulator-06-g` (`git show HEAD`).
The brief: `docs/briefs/round-06/m4-g.md`. Spec rows: FAC-001, FAC-013, FAC-014, FAC-016, FAC-020 and the new
FAC-021, FAC-022 (`docs/spec/fac.md`), TST-034 (`tst.md`), ADR 0015 (protocol versioning and what a request kind
carries), `mechsim/facade/CLAUDE.md`. Call cap 22. Change nothing.

Check, with file:line and severity (blocker, major, minor):
1. FAC-001 and TST-034: `mechsim/cli.py` imports exactly the three facade modules; the pin test
   (`tests/unit/test_facade_service.py:83-91`) is unedited and passes; no domain logic in the CLI handlers.
2. `Facade.import_urdf` and `Facade.fea_import`: thin; domain errors become `FacadeError` with code, message and
   requirement ID (FAC-020), never a traceback. The writer reports the FEA requirement ID is parsed out of the
   error message text "(INT-035)": that is fragile: say what the fix is (the exception carries the ID). Path
   confinement: which rule, is an escape (`..`, an absolute path outside `files_root`, a symlink) refused, tested?
3. Protocol: two new request kinds (`import_urdf`: `urdf`, `out`, optional `material`, optional `process`;
   `fea_import`: `result`, `design`), both answering `ok`; schema regenerated; conformance cases (a good import,
   a refused one each). The writer kept the protocol version at 1 because ADR 0015 has a single integer that
   must match exactly and a bump would break the browser client, which the brief said not to change: read
   ADR 0015 and say whether an additive request kind requires a bump under it, and what the ADR should say if it
   is silent. Does a server answering a write request over the socket (writing a design file on disk from a
   browser) fit the security posture the service has (token, 127.0.0.1, `files_root` confinement)?
4. `load_case` through the facade equals the files beside the archive byte for byte (asserted on a real run?),
   with the blob hash, the evaluation start and the design's joints; `validate` knows the `fea_result` kind. The
   writer's open issues: `export.design_joints` lets a `RecordError` through for an HDF5 file that is not a run
   archive (the facade catches it); a sweep whose archived case leaves `evaluate_from` open cannot serve
   `load_case`: are these defects to fix now or rows to state?
5. The three minors carried from U and F (the root-collision refusal's remedy, the unreadable-HDF5 test, the
   `8Hz` message).
6. R-18 and stale text: the writer lists `mechsim/integrity/CLAUDE.md`, `mechsim/design/CLAUDE.md`,
   `mechsim/CLAUDE.md` and the `fea_import.py` docstring as still saying the subcommand is to come: confirm and
   list any other stale sentence (README, `docs/human-test.md`, `int.md`, `des.md`).

Report: verdict (accept, accept with fixes, reject), findings in the order above, then the contract change for
the owner in three lines. Under 350 words.
