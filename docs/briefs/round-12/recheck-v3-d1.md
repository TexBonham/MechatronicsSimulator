# Narrow re-check of V3 and D1 together

One fresh Fable, on the branch that holds both fix rounds. Read-only, the general rules of `review-wave1.md`. The two fix briefs: `m9-v3-fix.md`, `m9-d1-fix.md`; the first reviews: `/home/user/coord-tools/review-m9-v3.md`, `review-m9-d1.md`. Not repeated: what those found to hold.

1. **What joins them, first:** through `suite --write-baseline` on a folder of your own with a stored `pass`: a design file edited, saved unchanged, deleted and broken (YAML that does not parse) before the run takes it, before the start, while the steps run and after the integrity results, for `integrity.yaml`, an override and a parts file. The baseline is untouched to the byte or holds what ran; the reason is told. D1's writer names one
   way in from reading: a file broken before the start, where the error has the reader's words alone.
2. `mechsim suite` names the file beside the design that changed, as `--report` does; nothing when nothing changed; "not known which" when the old archive is gone.
3. **False warnings:** the first review's table of sound switches and coils again, and ten more of your own; P1's mistakes 1 and 2 still warned of; the shipped files: three warnings.
4. **What no run reads:** the new test: take a value into the table that a run reads, and one out that it does not; does it see both?
5. D1's items 1 to 6, each by one probe of your own: an absolute override, a colon, a backslash, a deleted override, a damaged archive, a STEP file saved unchanged. A firmware file with a colon in its name is left out with a note: is the run then still told as one that repeats from its archive?
6. `MECHSIM_REQUIRE_REALTIME=1 pytest tests/unit/test_eng_stubs.py -k eng_029`: does the archiver's second reading cost a run anything measurable?
7. The rows changed in the two rounds: true, readable.

At most 28 calls. Text to `/home/user/coord-tools/review-m9-v3-d1-recheck.md`.
