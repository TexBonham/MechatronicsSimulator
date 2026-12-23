"""Tolerances stated in docs/spec, one constant per value, named by requirement ID.

To change one, edit the row's Tolerance cell and the constant here (docs/spec/README.md, "Changing a tolerance");
tests/invariant/test_spec_tolerances.py fails while the two differ. The engine's own (ENG) are in
core/engine/tests/spec_tolerances.hpp.
"""

BLD_015 = 0.02
BLD_016 = 0.02
BLD_017 = 0.02
BLD_019_FREQUENCY = 0.02
BLD_019_DEFLECTION = 1e-6
INT_005 = 1e-9
INT_007 = 1e-9
INT_008 = 1e-9
INT_010 = 1e-9
INT_011 = 1e-9
INT_012 = 1e-9
LIB_032 = 0.02
