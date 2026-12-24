"""Tolerances stated in docs/spec, one constant per value, named by requirement ID.

To change one, edit the row's Tolerance cell and the constant here (docs/spec/README.md, "Changing a tolerance");
tests/invariant/test_spec_tolerances.py fails while the two differ. The engine's own (ENG) are in
core/engine/tests/spec_tolerances.hpp. The ACC rows' limits also stand in their case files (test_cases/), which the same
test compares.
"""

ACC_034 = 0.02
ACC_037_PERIOD = 1e-3
ACC_037_AMPLITUDE = 0.02
ACC_039 = 0.02
ACC_040 = 0.02
ACC_041_FREQUENCY = 0.02
ACC_041_STEP = 1e-3
ACC_042 = 0.02
ACC_043_FREQUENCY = 0.02
ACC_043_STEP = 1e-3
BLD_015 = 0.02
BLD_016 = 0.02
BLD_017 = 0.02
BLD_019_FREQUENCY = 0.02
BLD_019_DEFLECTION = 1e-6
INT_005 = 1e-9
INT_006_CONTINUUM = 0.02
INT_006_CHAIN = 1e-6
INT_007 = 1e-9
INT_008 = 1e-9
INT_010 = 1e-9
INT_011 = 1e-9
INT_012 = 1e-9
INT_039 = 1e-8
LIB_022 = 0.1
LIB_032 = 0.02
