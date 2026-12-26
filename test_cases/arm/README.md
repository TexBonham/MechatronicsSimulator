Arm test suite: A1 to A9 (ACC-046 to ACC-054), the second design's cases (acceptance criterion 5, ACC-044; brief
M5-A2). Every case runs on the native adapter, starts static (`physics.static_start`, ENG-054) with its evaluation
start at 2 ms (the gantry's rule, `test_cases/gantry/README.md`), hanging (shoulder -pi/2, elbow 0; A9's elbow at
-2.3 rad) with the design load (0.575 kg, round 8 ruling 3) on the wrist; `suite.yaml` runs all of them against
`baseline.yaml`. Oracles: `docs/spec/acc.md` and `designs/arm/README.md`; each case's header derives its windows and
bounds. The end point is `pose:wrist.x` and `.y`, the displacement from the reference configuration (both joints at
zero, the wrist at (0.55, 0) m from the shoulder axis): a target (x, y) is (x - 0.55 m, y).

| Case | Test | Criteria (spec rows) |
|---|---|---|
| `A1.yaml` | Target (0.40, 0.10) m at power on, before homing | no step pulse, both brakes engaged, end point in the 1 mm band per coordinate, refused with not_homed (ACC-046) |
| `A2.yaml` | Home | each joint within 0.0125 rad of its switch angle (1 cm at the end point split evenly), the homed end point within 1 cm of FK(-1.6, -2.4) (ACC-047) |
| `A3.yaml` | Target (0.40, 0.10) m after homing, design load | end point within 1 cm of (-0.15, 0.10) m in pose:wrist (ACC-048) |
| `A4.yaml` | Five targets out of the reach or the joint ranges | no step pulse, end point in the 1 mm band, refused with outside_workspace (ACC-049) |
| `A5.yaml` | Extended pose (`joints 0 0`) held | end point within 1 cm of (0, 0) over the 5 s after arrival; shaft load torque within 2 % of tau / n over [arrival + 10.5, + 15.5] s through the torque margin (ACC-050) |
| `A6.yaml` | Motor power lost at the A5 pose | rail off, drop at most 1 cm from the pre-loss pose as half the peak-to-peak at most 5 mm (ACC-051) |
| `A7.yaml` | E-stop mid-move | rail and relay off from press + 20 ms, estop latched, no steps, release outputs low, drop at most 1 cm (ACC-052) |
| `A8.yaml` | Shoulder encoder stuck mid-move | encoder_mismatch by 16.761 s, no steps after, release outputs low (ACC-053) |
| `A9.yaml` | 2.5 kg lifted through horizontal | encoder_mismatch before the move would end (ACC-054); `overload_mass` an open parameter (the reference tier also runs 1.5 kg) |

Two forms recur. A hold band of the end point is stated per coordinate as half the peak-to-peak excursion (SCO-027
amplitude): max - min <= the band implies every sample within the band of the first, so the case is never looser than
the row; the acceptance tests also check the distance. A drop after a fault is the same statistic from the last row
before it. The shaft load torque has no case quantity; the torque margin (SCO-032) at rest is the part's 0 rpm point
(the holding torque, LIB-034) less abs(load torque), so a margin within 2 % x tau / n of T_h - tau / n is the load
within 2 %; the reference tier reads the load itself.

The baseline (brief M5-A2, 2026-12-18): written by `mechsim suite test_cases/arm --write-baseline`; a suite file needs
its baseline to exist, so the first was written from the folder without `suite.yaml` and the cases' baseline lines,
then rewritten by the suite with both (every case hash the committed file's).
Regenerated whole on landing 3 of round 12 (2026-12-25): each entry's `run` gains `design_files_hash` (SCO-011, brief M9-D1), `unset` since
no file of the arm's own lies beside its `design.yaml`; 57 entries, no status, value, limit or time moved, design and case hashes from edits
of those files' text since it was written.
