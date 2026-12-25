#include "mechsim/engine/drag.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string>

#include "mechsim/engine/engine_error.hpp"

namespace mechsim::engine {

namespace {

bool positive(double value) { return std::isfinite(value) && value > 0.0; }

void require(bool ok, const std::string& owner, const std::string& what) {
    if (!ok) {
        throw InvalidModelError(0.0, owner + ": drag " + what);
    }
}

}  // namespace

DragShape drag_shape(std::string_view name) {
    if (name == "area") {
        return DragShape::Area;
    }
    if (name == "sphere") {
        return DragShape::Sphere;
    }
    if (name == "box") {
        return DragShape::Box;
    }
    if (name == "cylinder") {
        return DragShape::Cylinder;
    }
    throw InvalidModelError(0.0, "drag shape '" + std::string(name) +
                                     "' is not in the table (area, sphere, box, cylinder; ENG-053)");
}

double projected_area(const Drag& drag, const Eigen::Vector3d& direction) {
    switch (drag.shape) {
        case DragShape::None:
            return 0.0;
        case DragShape::Area:
            return drag.area;
        case DragShape::Sphere:
            return std::numbers::pi * drag.radius * drag.radius;
        case DragShape::Box:
            return (std::abs(direction.x()) * drag.face_areas.x()) + (std::abs(direction.y()) * drag.face_areas.y()) +
                   (std::abs(direction.z()) * drag.face_areas.z());
        case DragShape::Cylinder: {
            const double axial = std::abs(direction.z());
            const double across = std::sqrt(std::max(0.0, 1.0 - (axial * axial)));
            return (drag.diameter * drag.length * across) +
                   (std::numbers::pi * drag.diameter * drag.diameter / 4.0 * axial);
        }
    }
    return 0.0;
}

void validate_drag(const Drag& drag, const std::string& owner) {
    if (drag.shape == DragShape::None) {
        return;
    }
    require(positive(drag.coefficient), owner, "coefficient must be finite and positive");
    const Eigen::Vector4d q = drag.orientation.coeffs();
    require(q.allFinite() && std::abs(q.squaredNorm() - 1.0) <= 1e-9, owner, "orientation must be a unit quaternion");
    switch (drag.shape) {
        case DragShape::Area:
            require(positive(drag.area), owner, "reference area must be finite and positive");
            break;
        case DragShape::Sphere:
            require(positive(drag.radius), owner, "sphere radius must be finite and positive");
            break;
        case DragShape::Box:
            require(positive(drag.face_areas.x()) && positive(drag.face_areas.y()) && positive(drag.face_areas.z()),
                    owner, "box face areas must be finite and positive");
            break;
        case DragShape::Cylinder:
            require(positive(drag.diameter) && positive(drag.length), owner,
                    "cylinder diameter and length must be finite and positive");
            break;
        case DragShape::None:
            break;
    }
}

Eigen::Vector3d DragForce::relative(const Eigen::Vector3d& velocity) const {
    if (across.has_value()) {
        return *across * (velocity - wind);
    }
    return velocity - wind;
}

Eigen::Vector3d DragForce::at(const Eigen::Vector3d& velocity) const {
    if (across.has_value()) {
        return -coefficient * (*across * (velocity - wind));
    }
    return -coefficient * (velocity - wind);
}

Eigen::VectorXd DragForce::generalized(const Eigen::MatrixXd& jacobian, const Eigen::Vector3d& velocity) const {
    return -coefficient * (jacobian.transpose() * relative(velocity));
}

Eigen::MatrixXd DragForce::damping(const Eigen::MatrixXd& jacobian) const {
    if (across.has_value()) {
        return coefficient * (jacobian.transpose() * *across * jacobian);
    }
    return coefficient * (jacobian.transpose() * jacobian);
}

}  // namespace mechsim::engine
