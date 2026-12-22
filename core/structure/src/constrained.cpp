#include "mechsim/structure/constrained.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <Eigen/QR>
#include <Eigen/SVD>

#include <algorithm>
#include <limits>
#include <optional>
#include <stdexcept>

namespace mechsim::structure {

namespace {

using Eigen::Index;
using Eigen::MatrixXd;
using Eigen::VectorXd;

void check_square(const MatrixXd& matrix, Index count, const char* what) {
    if (matrix.rows() != count || matrix.cols() != count) {
        throw std::invalid_argument(what);
    }
}

Index angle_count(const MatrixXd& stiffness, const MatrixXd& constraints) {
    const Index count = stiffness.rows();
    if (count == 0) {
        throw std::invalid_argument("the chain has no angle");
    }
    check_square(stiffness, count, "the stiffness matrix must be square");
    if (constraints.cols() != count) {
        throw std::invalid_argument("each constraint row needs one entry per angle");
    }
    return count;
}

MatrixXd allowed_basis(const MatrixXd& constraints, Index count) {
    const Index rows = constraints.rows();
    if (rows == 0) {
        return MatrixXd::Identity(count, count);
    }
    // Householder QR without pivoting spans the null space only for independent rows (numpy's matrix_rank rule).
    const Eigen::JacobiSVD<MatrixXd> singular(constraints);
    const VectorXd& values = singular.singularValues();
    const double tolerance =
        values.maxCoeff() * static_cast<double>(std::max(rows, count)) * std::numeric_limits<double>::epsilon();
    if (!(values.maxCoeff() > 0.0) || (values.array() > tolerance).count() < rows) {
        throw std::invalid_argument("the constraint rows are linearly dependent");
    }
    if (rows >= count) {
        MatrixXd none(count, 0);
        return none;
    }
    const Eigen::HouseholderQR<MatrixXd> factor(constraints.transpose());
    MatrixXd q = MatrixXd::Identity(count, count);
    q.applyOnTheLeft(factor.householderQ());
    return q.rightCols(count - rows);
}

MatrixXd projected(const MatrixXd& basis, const MatrixXd& matrix) {
    const MatrixXd right = matrix.lazyProduct(basis);
    return basis.transpose().lazyProduct(right);
}

VectorXd symmetric_eigenvalues(const MatrixXd& matrix) {
    const Eigen::SelfAdjointEigenSolver<MatrixXd> solver(matrix, Eigen::EigenvaluesOnly);
    if (solver.info() != Eigen::Success) {
        throw std::invalid_argument("the eigenvalue iteration did not converge");
    }
    return solver.eigenvalues();
}

}  // namespace

std::optional<double> constrained_deflection(const MatrixXd& stiffness, const MatrixXd& constraints,
                                             const VectorXd& influence, double load) {
    const Index count = angle_count(stiffness, constraints);
    if (influence.size() != count) {
        throw std::invalid_argument("the influence needs one entry per angle");
    }
    const MatrixXd basis = allowed_basis(constraints, count);
    const Index size = basis.cols();
    if (size == 0) {
        return 0.0;
    }
    const MatrixXd reduced = projected(basis, stiffness);
    const VectorXd magnitudes = symmetric_eigenvalues(reduced).cwiseAbs();
    const double tolerance = magnitudes.maxCoeff() * static_cast<double>(size) * std::numeric_limits<double>::epsilon();
    if ((magnitudes.array() > tolerance).count() < size) {
        return std::nullopt;
    }
    const VectorXd right = load * basis.transpose().lazyProduct(influence);
    const VectorXd reduced_angles = reduced.ldlt().solve(right);
    const VectorXd angles = basis.lazyProduct(reduced_angles);
    return influence.dot(angles);
}

double constrained_lowest_eigenvalue(const MatrixXd& stiffness, const MatrixXd& mass, const MatrixXd& constraints) {
    const Index count = angle_count(stiffness, constraints);
    check_square(mass, count, "the mass matrix must match the stiffness matrix");
    const MatrixXd basis = allowed_basis(constraints, count);
    if (basis.cols() == 0) {
        throw std::invalid_argument("the constraints hold every angle; there is no mode");
    }
    const MatrixXd reduced_mass = projected(basis, mass);
    if (Eigen::LLT<MatrixXd>(reduced_mass).info() != Eigen::Success) {
        throw std::invalid_argument("the mass matrix on the allowed angles is not positive definite");
    }
    // K is positive semidefinite; one it does not hold positive definite has a zero-stiffness mode.
    const Eigen::LLT<MatrixXd> cholesky(projected(basis, stiffness));
    if (cholesky.info() != Eigen::Success) {
        return 0.0;
    }
    // The lowest lambda of K x = lambda M x is 1 / mu for the largest mu of M x = mu K x, the largest eigenvalue of
    // L^-1 M L^-T with K = L L^T: a symmetric eigensolver gives its largest eigenvalue to a few eps relative, and K is
    // well conditioned (k I on a clamped root's springs), where the smallest eigenvalue of L_M^-1 K L_M^-T would carry
    // eps times the chain's eigenvalue spread (1e-11 on a 16-segment clamped-clamped member).
    MatrixXd standard = reduced_mass.selfadjointView<Eigen::Lower>();
    for (int pass = 0; pass < 2; ++pass) {
        for (Index column = 0; column < standard.cols(); ++column) {
            const VectorXd values = standard.col(column);
            standard.col(column) = cholesky.matrixL().solve(values);
        }
        standard.transposeInPlace();
    }
    const VectorXd values = symmetric_eigenvalues(standard);
    return 1.0 / values(values.size() - 1);
}

}  // namespace mechsim::structure
