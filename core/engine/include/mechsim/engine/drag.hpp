#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace mechsim::engine {

// Quadratic air drag (ENG-053, ruling M4-7).
//
// Law. A body or rope segment with drag data feels F = -c abs(u) u at its reference point, c = (1/2) rho C_d A, u the
// point's velocity relative to the air (u = v - w, w the model's uniform wind; still air is w = 0) and rho the
// model's air density. A body's reference point is its centre of mass and v the com's world velocity, J v with J the
// point Jacobian (so a Free body's body-frame velocity coordinates enter only through J, whatever its spin). The
// force acts at the com: no aerodynamic torque (no moment about the com, no rotational damping by the air).
//
// Implicit form. The step freezes the magnitude at the start: F = -k (J v_end - w), k = c(A(u_s)) abs(u_s), u_s the
// start-of-step relative velocity. It adds k J^T J to D and -k J^T u_s to f, the form of joint friction (ENG-014) and
// contact friction (ENG-020): (H + h D) dv = h (f - bias) then gives the end force above. Reasons:
//   (1) dissipative for any end velocity: in still air its power is -k abs(J v_end)^2 <= 0. The tangent (Newton)
//       linearisation F(v_0) + dF/dv (v - v_0) is not: in one dimension its power is c abs(v_0) (v_0 - 2 v_1) v_1,
//       positive for 0 < v_1 < v_0 / 2, so another force that more than halves the speed within a step makes the
//       drag push forward (the energy oracle of round 5 ruling 66 would fail);
//   (2) exact for drag alone: dv/dt = -(c / m) v^2 has v(h) = v_0 / (1 + c v_0 h / m), and the secant step
//       m (v_1 - v_0) = -h c v_0 v_1 gives exactly that.
// A point leaving rest (u_s = 0) gets no drag in its first step: an error of order c v_1^2 h in that step's impulse.
// Recorded (brief M9-E2): the default tier's reactions carry the end force above, what the step applied, a rope
// segment's likewise (`DragForce`); so a point leaving rest against the air records none in that step.
//
// Shapes. A is evaluated for the direction u_hat of u_s, expressed in the drag frame (the body frame turned by
// `orientation`):
//   Area      A as given;
//   Sphere    A = pi r^2;
//   Box       A(u_hat) = abs(u_x) A_x + abs(u_y) A_y + abs(u_z) A_z, the face areas normal to the frame axes (the
//             exact projected area of a box: each face pair projects to its area times abs(cos));
//   Cylinder  axis along frame z, diameter d, length l, theta between u_hat and the axis:
//             A = d l sin(theta) + (pi d^2 / 4) abs(cos(theta)).
//
// Rope segments. Each segment of a rope with drag data (Rope::drag_coefficient, Rope::diameter) is a cylinder in cross
// flow: A = d l (l the segment's rest length), u the component of the segment's mid-point velocity relative to the air
// normal to the segment direction n at the step's start, u = P (v_mid - w), P = I - n n^T; axial flow is neglected.
// The force acts at the mid point, so half of it reaches each end point (the lumping of the segment's mass, ADR
// 0016); the half at a world end is taken by the world. It adds k J_m^T P J_m to D and -k J_m^T u_s to f, J_m =
// (J_a + J_b) / 2; dissipative by the same argument (its power is -k abs(P J_m v_end)^2 in still air).
enum class DragShape : std::uint8_t { None, Area, Sphere, Box, Cylinder };

struct Drag {
    DragShape shape = DragShape::None;                                    // None: no drag on the body
    double coefficient = 0.0;                                             // C_d, finite and > 0
    double area = 0.0;                                                    // Area: m^2, > 0
    double radius = 0.0;                                                  // Sphere: m, > 0
    Eigen::Vector3d face_areas = Eigen::Vector3d::Zero();                 // Box: m^2 normal to x, y, z, > 0
    double diameter = 0.0;                                                // Cylinder: m, > 0
    double length = 0.0;                                                  // Cylinder: m, > 0
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();      // drag frame in the body frame
};

// The air's force at one reference point as the step holds it, k and P frozen at the step's start, and what it puts in
// the step: one place for f, D and the force applied. `at` gives the force at the start (the start velocity) and the
// one the step applied (the velocity it solved). Velocities are the reference point's in the world, J its Jacobian.
struct DragForce {
    double coefficient = 0.0;                        // k = c(A(u_s)) abs(u_s), N s/m
    std::optional<Eigen::Matrix3d> across;           // P: a rope segment's I - n n^T; empty for a body, whose P is I
                                                     // (a product with I would round k J^T J otherwise)
    Eigen::Vector3d wind = Eigen::Vector3d::Zero();  // w, m/s

    [[nodiscard]] Eigen::Vector3d relative(const Eigen::Vector3d& velocity) const;  // u = P (velocity - w), m/s
    [[nodiscard]] Eigen::Vector3d at(const Eigen::Vector3d& velocity) const;        // -k u, N
    // -k J^T u, for f, and k J^T P J, for D.
    [[nodiscard]] Eigen::VectorXd generalized(const Eigen::MatrixXd& jacobian, const Eigen::Vector3d& velocity) const;
    [[nodiscard]] Eigen::MatrixXd damping(const Eigen::MatrixXd& jacobian) const;
};

// "area", "sphere", "box", "cylinder"; any other name throws InvalidModelError (a shape the table does not hold).
[[nodiscard]] DragShape drag_shape(std::string_view name);

// Projected area for the unit direction `direction` given in the drag frame; 0 for DragShape::None.
[[nodiscard]] double projected_area(const Drag& drag, const Eigen::Vector3d& direction);

// Throws InvalidModelError naming `owner` when a value is negative, zero or not finite for its shape.
void validate_drag(const Drag& drag, const std::string& owner);

}  // namespace mechsim::engine
