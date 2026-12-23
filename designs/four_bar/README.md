# designs/four_bar/

A planar crank-rocker, the example of a closed loop in a design file (DES-056, DES-057, ADR 0021). Three bodies on a
joint tree (world to crank to coupler, world to rocker) and one entry in `closures`, the hinge `rocker_pin` between
coupler and rocker. No motor, no controller, no contact. Cases: `test_cases/four_bar/`.
