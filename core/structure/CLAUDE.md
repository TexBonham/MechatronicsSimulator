# core/structure: contract

Namespace `mechsim::structure`; library `mechsim_structure` (Eigen only, no engine type). The linear algebra of the
builder's lumped chain (BLD-019, BLD-040), moved out of numpy's and scipy's CPU-dispatched BLAS and LAPACK so a
recording does not follow the CPU (INV-023, brief M6-D1). `mechsim/builder/structure.py` assembles K, M and the
constraint rows C in the chain's hinge angles (elementwise operations only) and calls these through the binding.

## Header (`include/mechsim/structure/constrained.hpp`)

| Function | Does |
|---|---|
| `constrained_deflection(K, C, a, load) -> std::optional<double>` | a^T theta for K theta = load a on the null space of C (B: Householder QR of C^T, the identity when C has no row); `nullopt` when B^T K B has rank below its size (numpy's `matrix_rank` rule: singular values above max times size times eps), a mechanism; 0 when C leaves no angle |
| `constrained_lowest_eigenvalue(K, M, C) -> double` | lowest lambda of B^T K B x = lambda B^T M B x as 1 / the largest eigenvalue of L^-1 B^T M B L^-T, B^T K B = L L^T (a few eps relative; LAPACK's Cholesky of M left 7e-13 on the gantry's 16-segment clamped-clamped member); 0 when B^T K B is not positive definite (a zero-stiffness mode) |

Both throw `std::invalid_argument` on mismatched sizes or no angle; the eigenvalue also on B^T M B not positive
definite, no allowed angle, or a non-converging iteration.

## Conventions

- Determinism (invariant 4): compiled at the baseline instruction set, no runtime dispatch; every product is
  `lazyProduct` (coefficient-based) and the eigenvalue's triangular solves are vector `solve`s (one column at a
  time), because Eigen's blocked kernels size their blocks from cache sizes read from the CPU at run time. Eigen's
  LLT is the one blocked path left: unblocked below size 32, blocked from 32 with those cache-derived block sizes;
  below 32 allowed angles (hinges less constraint rows; shipped members have at most 17 hinges) nothing reads the
  cache sizes, from 32 unmeasured (by reading, the arithmetic changes only past a block depth of a few hundred).
  Keep these when editing; Eigen's cache sizes are not pinned.
- Constraint rows must be independent (the `matrix_rank` rule on C via `JacobiSVD`); dependent rows throw, since the
  unpivoted QR would give a wrong basis. The builder's rows (end influence, ones) are from two hinges on; a
  clamped-clamped chain of one segment has one hinge for its two rows, so both functions throw, and one of two segments
  (or clamped-roller of one) has independent rows that leave no angle, so the eigenvalue throws and the deflection is 0.
  `structure.py` raises either as `ChainError`, a build failure naming the body (BLD-019, BLD-040).
- Binding: `core/bindings/src/bind_structure.cpp`, top-level `mechsim._core_ext.constrained_deflection(stiffness,
  constraints, influence, load)` (None for a mechanism) and `constrained_lowest_eigenvalue(stiffness, mass,
  constraints)`; numpy arrays in, floats out. Top level, not the `engine` submodule, so the builder may import it
  (`tools/check_imports.py`).
- Tests: `tests/test_constrained.cpp` (`ctest --preset debug -R "^structure\."`), closed forms of the chain as
  `structure.py` assembles it (cantilever, simply supported, clamped-clamped deflections; one- and two-segment
  frequencies), constraint ordering, the mass-scaling accuracy, refusals (dependent rows included).
