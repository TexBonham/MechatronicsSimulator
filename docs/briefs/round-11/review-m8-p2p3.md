# Review brief: M8-P2 and M8-P3 together (what the proof's reader found)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. One review for both halves, on the branch that joins them; worktree, head and base are in the prompt. Briefs: `m8-p2.md`
(messages and checks), `m8-p3.md` (the guide, ACC-055), what they answer: `m8-p1-report.md`, all in `/home/user/MechatronicsSimulator-10-coord/docs/briefs/round-11/`.

Scratch: `/home/user/scratch-11-p2p3-review/`, removed at the end by its name. No edit in any worktree, no commit, no `uv sync`, no checkout; `/home/user/my-slide/` is read only. `-n 2` at most, slow commands in the
background or side by side. Every shell: `export UV_SYSTEM_CERTS=1; unset UV_NATIVE_TLS`, `uv run --no-sync`. Call cap 45.

## Check, in this order

1. **A case that ran and is now refused.** The costly error of P2's item 4: `validate` says no to a case a run takes. Every shipped case and suite, cases with sweeps, variations, faults, `--set`, open parameters, an emulated case; then ten of your
   own at the edges. And the other way: what does a run still refuse, from the case and its design alone, that `validate` passes?
2. **An error lost.** One line per error, "told once", criteria lines without the cause: take a file with three different errors, two files with one each, an error in a list's third item, a very long value, an error text with a
   line break; `validate` on one path, on several, on the folder; `run`; `suite`; the facade's answer (JSON) that a browser shows. Is each error there once, with its file and its place? Did any stored reason, score or baseline rule change
   (TST-027: a design that keeps a case from running leaves the baseline alone)?
3. **The rated-load line** (INT-039): the number, the time and the unit against the row in `integrity.json`; a load exactly at the capacity; two tools; a tool without a payload; a rope payload; at `warn`; no `rating` entry. Does the flagged line stand as before?
4. **The fields a message names**: right for nested models, unions and lists? Does it ever name a field that would be refused?
5. **The guide, as a reader who knows nothing else.** Follow its new sections with a machine of your own that slides on a screw. Then check ten of its facts by a run or in the code, the ones that would cost a reader most if wrong: `dir`, the switch's level, "from the third tick on",
   `evaluate_from` on each kind of check, `static_start`, the box's size and place, the data sheet table, `substeps`. A sentence stronger than what is so?
6. **ACC-055's test.** Does it prove the row? Break the lift in three ways the row would have to notice. The bound on the holding torque (1e-3, from the creep of the loss): derive it yourself. Is the fixture what P1 made (`diff -r` against `/home/user/my-slide/lift`)?
7. Nothing else moves: recordings, digests, statuses of the shipped cases. New spec text marked proposed and no stronger than the code. Tests changed: only texts, none loosened.

## Report

Accept, accept with fixes, or reject; findings by severity with file:line, evidence (the file you used and the output) and the fix; what you probed that held; what you did not check. Write the full text to
`/home/user/coord-tools/review-m8-p2p3.md` as well.
