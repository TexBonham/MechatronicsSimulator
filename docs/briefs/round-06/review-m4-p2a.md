# Review: M4-P2a (recording path cost; Windows debug `long` label)

Reviewer: Fable (general-purpose), read-only. Review from the brief and the diff only, never the writer's summary.
The commit under review is the tip of `wip/06-p2a` in `/home/user/MechatronicsSimulator-06-p2a` (`git show HEAD`).
The brief: `docs/briefs/round-06/m4-p2a.md`; the profile it acts on: `docs/briefs/round-06/report-p1.md`. Spec
rows: the REC and KER rows the writer cites for the tick record and the coupling digest (`docs/spec/rec.md`,
`ker.md`), REC-019 (streaming), invariant 4. Numerical probes go in `/home/user/scratch-06-rp2a/`. Call cap 25.
Change nothing in the repository.

The contract is byte-identical recordings. Check, with file:line and severity (blocker, major, minor):
1. The digest (`core/bindings/src/canonical.cpp`, `canonical.hpp`, `mechsim/testing/core_driver.py`): the
   canonical text is now built in C++. Is it byte-identical to the old Python form for every payload type and
   value? Probe it yourself against the oracle the test keeps (the old pure-Python canonical form in
   `tests/unit/test_payload_digest.py`): floats (negative zero, subnormals, values whose shortest round-trip
   repr switches between fixed and exponent notation at 1e16 and 1e-4, 5e-324, 1.7976931348623157e308, inf,
   -inf, nan), integers above 2^53 and negative, booleans against integers, None, empty and nested containers,
   strings with non-ASCII, quotes, backslashes and control characters, field order, dict key order. The writer
   notes a behaviour change: a payload string that is not valid UTF-8 now raises `ValueError` where it raised
   `UnicodeDecodeError`: is either reachable, and does the row say so? Does `std::to_chars` shortest formatting
   match Python's `repr` for every double, including the exponent's form (`1e+16` against `1e16`, two-digit
   exponents)? Is any digest skipped by an "unchanged" shortcut, and if so is "unchanged" established exactly?
2. Rows and recording (`bind_recorder.cpp`, `bind_cosim.cpp`, `mechsim/record/stream.py`, the drain loop): a
   bulk `write_block` path that "refuses to run while a subscriber is registered": so with a subscriber the old
   per-row path runs: are both paths proven to write identical archives (a test that runs the same case with and
   without a subscriber and compares every dataset), and does REC-019's streaming behaviour hold (rows delivered
   during the run, in order, none dropped or duplicated)?
3. The archive comparison: the writer reports G3, P1 and G5 identical to reference archives on every dataset and
   attribute. Repeat it for the pendulum yourself (reference from the commit's parent: build is expensive, so if
   you cannot build the parent, say so and instead check the test that pins digests against the retained oracle
   on a real run). Is there a test in the fast tier that would fail on any digest or row difference?
4. Timings: G3 49.5 to 52.5 s before, 14.2 to 20.1 s after; pendulum 4.5 to 2.2 to 2.7 s: plausible from the
   profile (digest 31 s, rows 6.4 s)? Not a correctness matter; say if the numbers are inconsistent.
5. The `long` label: applied through Catch2 name patterns in `core/engine/CMakeLists.txt` (no test source
   changed): do the patterns select exactly the long-horizon tests the profile lists and nothing else, do the
   labelled and unlabelled sets still add up to every test (574), and does `.github/workflows/cpp.yml` exclude
   `reference|long` on the windows-debug test step only, with a comment saying where those tests still run? The
   writer leaves three slow tests unlabelled because their CMake files were outside its ownership
   (`physics_native` "drive vanishing at ten substeps", two `integrity_tests`): note for a follow-up.
6. Invariants 4, 5, 9 (bindings stay the only Python entry to the core; no engine type leaks), C++ rules (braces,
   no ternary, no raw owning pointers), R-18.

Report: verdict (accept, accept with fixes, reject), findings in the order above. Under 400 words.
