# M8-U2 fix round

On resume, same worktree and branch. From the audit (Sonnet, at a52e72f):

1. `_built_on` (`mechsim/library/registry.py:241`): a type with `transmission` is checked by its form alone, so one that also names a
   signal-layer built-in in `plugin.cpp` loads (tried by the coordinator: a gearbox on `step_dir_driver` and one on `brake`; both were
   refused before this brief), and `validate` then asks for that built-in's pins. Check both; the case goes into
   `test_library_declarations.py`.
2. Stale: `docs/spec/lib.md:91` ("Joint a brake acts on ... not in the catalog type"); BLD-045 (`bld.md:77`: a type that declares the form
   `gear_pair`, not a `gear_pair` instance); the contracts `mechsim/library/CLAUDE.md:14`, `design/CLAUDE.md:25`, `builder/CLAUDE.md:34` and `67`. Only the
   rows this brief changed; section line numbers are set at the landing.

From the stage review (Fable, at a52e72f: accept with fixes, no wrong result in silence in what the brief added; its text is
`/home/user/coord-tools/review-m8-u2.md`):

3. Its F1 is item 1, reached from the other side: a screw whose `plugin.cpp` is `brake` runs, and `validate` asks for a brake's power and
   release pin. The rule: on a type that declares a form, a `plugin.cpp` that names a signal-layer built-in, or another form, is refused when
   the file loads, naming the type, the form and what `plugin.cpp` names; the form's own word or a word nothing knows stays accepted.
   Tests with `brake`, `step_dir_driver`, `limit_switch` and `lead_screw` beside `gear_pair`.
4. `designs/GUIDE.md`, "Parts and types of your own" (about line 398): one sentence, that for a transmission `plugin.cpp` is a label no run
   reads and takes the form's own word.
5. Wording in `registry.py` (258, 266, 273): "which needs no field 'position' under 'senses', which it does not read" reads as nothing to do.
   Say what stands in the file and to remove it. A type with no `senses` on the IMU's built-in is told of a target `joint` it never wrote:
   leave that half out where `senses` is absent.
6. DES-058's row (`des.md:87`) ends "A type is known by the built-in it declares or by its category, never by its name": add the form and the
   declarations. F1's branch edits the same row in another clause: change that sentence only.
7. LIB-008's second half: say what is equal, the neutral model and the wiring, and a short run of each scene (5 ms, no commands).
8. Its N1, taken in: a belt-form part with `self_locking: true` runs as if it were false, in silence (the reviewer's slide fell 23.63 mm in
   100 ms with the flag and without). Refuse it where the gear's is (`_transmission`), in `validate` and the build in the same words, with
   the sentence in the row that holds the gear's refusal (LIB-040 or BLD-005), marked proposed. No shipped part states it true. The
   comment in `FORMS` that records the silence goes.
9. The finder of comparisons by name (the guard test): its docstring lists what it cannot see; add `endswith`, `split`, `removeprefix`.

Not in this round: its N2 (a wrong rope beside an open value passes `validate`, every run refuses it): recorded for P1 and the gate.

Rules as in the brief: `/home/user/MechatronicsSimulator-09-h1` on `wip/11-u2`; spec edits in the same commit; the three declarations and their rows
stay marked proposed; filtered tests while iterating, one run of the changed files' tests with the invariant tier at the end (`-n 2`), the
full tier is CI's. Commit as Tex Bonham, no trailers, push. Report: what changed per item, what you could not do.
