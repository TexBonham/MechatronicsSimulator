# M8-R1 fix round (draft: the stage review's findings are added when it reports)

On resume, same worktree and branch. From the audit (Sonnet, at 7ad834b), both read again in the code by the coordinator:

1. `payload_loads` (`mechsim/integrity/inputs.py`): a payload of the run whose weld force or carrier is not in the recording gives no
   carrier, and the report then says "the run has no payload on any body". An `IntegrityError` that says the load could not be read, as
   the fixed joint's path has it; with a test.
2. `rating` after an evaluation start past the last sample, or on a run that broke off before it: the window is empty, `peak` gives 0
   and the row reads 0 kg with no flag. No row, and a note that the tool was not judged because no sample is left; with a test.
3. `ROUND_OFF` (`checks/rating.py`) is tied to INT-039's cell by no test (`docs/spec/README.md`, "Changing a tolerance"), and the flag's tests
   sit at 1e-6 either side: one test that ties it, one at the edge.
4. `run_inputs` reads the payload and the tools for every design with an `integrity.yaml`, listed `rating` or not, so an error there ends
   a run that never asked for the check. Read them only where the check is listed, or show that no design can meet the error otherwise.
