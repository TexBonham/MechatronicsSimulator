#pragma once

#include <Eigen/Core>

#include <optional>

namespace mechsim::structure {

// The linear algebra of the builder's lumped chain (BLD-019, BLD-040): `mechsim.builder.structure` assembles the
// chain's stiffness K, mass M and constraint rows C in its hinge angles (elementwise products and sums only) and these
// solve on the angles C allows, theta = B x with B an orthonormal basis of the null space of C (Householder QR of
// C^T; the identity when C has no row).
//
// Determinism (invariant 4, INV-023): compiled at the build's baseline instruction set with no runtime CPU dispatch;
// every product is coefficient-based and the eigenvalue's triangular solves are vector solves, because Eigen's blocked
// matrix kernels size their blocks from the cache sizes it reads from the CPU at run time. Eigen's LLT is the one
// blocked path left: unblocked below size 32, blocked from 32 with those cache-derived block sizes. So with fewer than
// 32 allowed angles (the hinge count less the constraint rows; the shipped members have at most 17 hinges) nothing
// here reads the cache sizes; from 32 the block depth, a few hundred by reading Eigen 3.4.0, would change the
// arithmetic only below the size (unmeasured).

// The deflection influence^T theta under the load `load` times `influence`, K theta = load influence on the allowed
// angles; std::nullopt when B^T K B has rank below its size (numpy's matrix_rank: singular values above the largest
// times the size times machine epsilon), a mechanism. 0 when C leaves no angle. Throws std::invalid_argument on
// mismatched sizes, no angle at all, or linearly dependent constraint rows (the same rank rule on C).
std::optional<double> constrained_deflection(const Eigen::MatrixXd& stiffness, const Eigen::MatrixXd& constraints,
                                             const Eigen::VectorXd& influence, double load);

// The lowest eigenvalue lambda of B^T K B x = lambda B^T M B x, computed as 1 / mu for the largest mu of
// B^T M B x = mu B^T K B x (relative error a few eps when B^T K B is well conditioned); 0 when B^T K B is not positive
// definite (K is positive semidefinite, so that is a zero-stiffness mode). Throws std::invalid_argument on mismatched
// sizes, no allowed angle, linearly dependent constraint rows, B^T M B not positive definite, or an eigenvalue
// iteration that does not converge.
double constrained_lowest_eigenvalue(const Eigen::MatrixXd& stiffness, const Eigen::MatrixXd& mass,
                                     const Eigen::MatrixXd& constraints);

}  // namespace mechsim::structure
