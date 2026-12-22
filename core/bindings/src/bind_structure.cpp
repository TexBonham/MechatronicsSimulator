#include <Eigen/Core>
#include <optional>
#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "bindings.hpp"
#include "mechsim/structure/constrained.hpp"

namespace py = pybind11;

namespace mechsim::bindings {

// Plain numbers in and out (invariant 5: no engine type crosses): `mechsim.builder.structure` assembles its chain and
// solves it here (BLD-019, BLD-040), so the calibration does not run on numpy's CPU-dispatched BLAS kernels (INV-023).
void bind_structure(py::module_& m) {
    m.def(
        "constrained_deflection",
        [](const Eigen::MatrixXd& stiffness, const Eigen::MatrixXd& constraints, const Eigen::VectorXd& influence,
           double load) -> std::optional<double> {
            return structure::constrained_deflection(stiffness, constraints, influence, load);
        },
        py::arg("stiffness"), py::arg("constraints"), py::arg("influence"), py::arg("load"),
        "influence^T theta for K theta = load influence on the null space of the constraint rows; None for a "
        "mechanism (mechsim/structure/constrained.hpp).");
    m.def(
        "constrained_lowest_eigenvalue",
        [](const Eigen::MatrixXd& stiffness, const Eigen::MatrixXd& mass, const Eigen::MatrixXd& constraints) {
            return structure::constrained_lowest_eigenvalue(stiffness, mass, constraints);
        },
        py::arg("stiffness"), py::arg("mass"), py::arg("constraints"),
        "Lowest eigenvalue of K x = lambda M x on the null space of the constraint rows "
        "(mechsim/structure/constrained.hpp).");
}

}  // namespace mechsim::bindings
