#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace mechsim::engine {

// In-house collision detection (ADR 0002, ENG-016 to ENG-019). No collision library is linked (ENG-018).
//
// Narrow phase, a to b (normal points from a to b; depth > 0 is penetration):
//   sphere-sphere, sphere-capsule, capsule-capsule, sphere-box: closed form, one contact.
//   any shape-plane: closed form per support feature (sphere 1, capsule 2 cap centers, box 8 corners, hull every
//     vertex, cylinder 4 rim points per end cap, the first at the exact deepest rim point), one contact per
//     penetrating feature, each with weight 1.
//   every other pair (box-capsule, cylinder-*, hull or box against a capsule or cylinder): GJK for overlap, EPA for
//     depth, normal and witness points, one contact with weight 1. Cylinder is exact (its own support function).
//   box-box, box-hull, hull-hull (two polytopes): GJK and EPA, then the face manifold below when the contact is a face
//     contact, else EPA's one point (an edge against an edge, a corner or an edge into a face).
// The EPA contact point is the midpoint of the two witness points (deepest point of a inside b, of b inside a).
//
// Face manifold (ENG-016, ENG-019, brief M4-E14; closes ruling 23's one witness point). With EPA's normal n (a to b):
//   reference candidates: the face of a whose outward normal has the largest dot with n, the face of b whose outward
//   normal has the largest dot with -n (equal dots: the lower face index; face order is a fixed function of the
//   shape). The reference face is the candidate with the larger dot (equal: a's), the incident face the other.
//   Threshold: each face carries the angle phi / 4, phi the smallest angle between its normal and an adjacent face's
//   normal (a box: 90 degrees, so 22.5 degrees). On the Gauss map the edge between faces f and g is the support feature
//   for every direction strictly between their normals; its most edge-like direction is the bisector, phi / 2 from f.
//   A direction is classed with the nearer of f and that bisector, so the face class is the cap of radius phi / 4
//   about f: a face contact when angle(n_ref, +-n) <= phi_ref / 4 and angle(n_inc, -n_ref) <= phi_inc / 4. Otherwise
//   the contact keeps EPA's one point. phi / 4 is a convention (the class boundary halfway to the edge's bisector),
//   not a derivation: nothing makes the force continuous there. At the threshold the total sum w_i K_n d_i jumps:
//   for an edge-down box the manifold's sum w_i d_i is half of EPA's depth (the polygon's depths run linearly from
//   0 to the deepest), for a corner-down box a quarter, so tilting from 22.49 to 22.51 degrees takes the force from
//   0.5 (edge) or 0.25 (corner) to 1.0 of K_n times EPA's depth (brief M4-E14b, review).
//   Clipping: the incident polygon is clipped against the reference face's side planes (Sutherland and Hodgman;
//   exactly repeated consecutive vertices dropped). Fewer than three vertices, a non-positive area, or no vertex
//   below the reference plane: EPA's one point. Each vertex p_i gives a contact with depth d_i = max(0, n_ref .
//   (r_0 - p_i)) (r_0 on the reference face), point p_i + d_i n_ref / 2 (the midpoint, as EPA's), normal the
//   reference normal oriented a to b. A vertex above the plane keeps depth 0 (no force) and its weight.
//   Weights: fan triangles T_i = (c, p_i, p_i+1) from the area centroid c, areas A_i projected on n_ref (the
//   incident plane's own areas are these over cos, the same shares); w_i = (A_i-1 + A_i) / (2 A): a third of each
//   adjacent triangle, renormalised by the rim's two thirds; sum w_i = 1 and sum w_i p_i = c, since
//   sum A_t (c + p_t + p_t+1) / 3 = A c.
//   Order: counterclockwise about whichever of +-n has its first nonzero component positive, from the
//   lexicographically least point; no point depends on EPA's iteration history (only on which face pair it selected).
//   Swapping a and b gives the same set of points with the same depths and weights (so the same forces) and the
//   opposite normal, not always the same order: polygon vertices tied in a coordinate differ in their last bits
//   between the two clippings, which moves the start of the cycle (80 of 300 axis-aligned pairs, 24 of 300 yawed;
//   the set and the forces agree to 1e-13).
//   (b) Continuity across a vertex-count change: a corner of the incident face crossing a side plane enters as two
//   vertices at the same position; the triangle between them has zero area, so their weights add up to the one
//   vertex's weight before, and the force sum w_i K_n d_i and its moment move continuously with the vertices.
//   (c) Shrinking overlap: as the polygon shrinks to a point every p_i tends to that point and sum w_i = 1, so the
//   manifold tends to one point carrying the whole K_n d, EPA's form. Shrinking to a segment (a face sliding off an
//   edge) keeps sum w_i K_n d and the moment about the segment's middle; below a width equal to the depth EPA's
//   minimum translation turns the normal, as in every penalty form.
//   Second order: a face tilted by theta about an in-plane axis has depths d_0 + rho_i tan(theta), rho_i the distance
//   from the axis in the reference plane (r_i cos(theta) along the tilted face, so d_0 + r_i sin(theta)).

enum class ShapeKind : std::uint8_t { Sphere, Capsule, Box, Cylinder, Plane, ConvexHull };

// The neutral model's shape names: sphere, capsule, box, cylinder, plane, convex_hull. Any other name throws
// InvalidModelError naming it (ENG-017).
[[nodiscard]] ShapeKind shape_kind(const std::string& name);
[[nodiscard]] const char* shape_name(ShapeKind kind);

// One face of a box or convex hull, shape frame.
struct PolytopeFace {
    Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();  // outward, unit
    std::vector<Eigen::Vector3d> vertices;              // counterclockwise about the normal, convex
    double face_angle = 0.0;                             // phi / 4, rad: the face-contact threshold
};

struct Shape {
    ShapeKind kind = ShapeKind::Sphere;
    double radius = 0.0;                                   // sphere, capsule, cylinder, m
    double half_length = 0.0;                              // capsule cap centers and cylinder caps at +-z, m
    Eigen::Vector3d half_extents = Eigen::Vector3d::Zero();  // box, m
    std::vector<Eigen::Vector3d> vertices;                 // convex hull, shape frame, m
    std::vector<PolytopeFace> faces;                       // convex hull faces (to_shape fills them; else on demand)
};

// Shape frame in world: x_world = position + rotation * x_shape. Plane: half-space z <= 0 of the shape frame.
struct Pose {
    Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
};

struct ContactPoint {
    Eigen::Vector3d point = Eigen::Vector3d::Zero();   // world, m
    Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();  // unit, world, from a to b
    double depth = 0.0;                                // >= 0, m; 0 only for a manifold vertex above the plane
    double weight = 1.0;                               // share of the pair's K_n and C_n; a manifold's sum to 1
};

struct CollisionLimits {
    int gjk_iterations = 64;   // >= 1
    int epa_iterations = 128;  // >= 1
    double tolerance = 1e-12;  // m: EPA support gain at which the closest face is final; GJK separation margin
    bool face_manifold = true;  // test seam: false keeps EPA's one point for every polytope pair (ruling 23's form)
};


struct Aabb {
    Eigen::Vector3d min = Eigen::Vector3d::Zero();
    Eigen::Vector3d max = Eigen::Vector3d::Zero();
};

// Validates sizes (finite, > 0; hull 4 to max_hull_vertices finite vertices); throws InvalidModelError with `label` prefixed.
void validate_shape(const Shape& shape, const std::string& label);

[[nodiscard]] Aabb bounds(const Shape& shape, const Pose& pose);  // plane: unbounded
[[nodiscard]] bool overlaps(const Aabb& a, const Aabb& b);
// Broad phase: index pairs (i < j) whose boxes overlap, in ascending (i, j) order.
[[nodiscard]] std::vector<std::pair<std::size_t, std::size_t>> broad_phase(const std::vector<Aabb>& boxes);

// Narrow phase; empty when the shapes do not penetrate. Plane-plane is always empty.
[[nodiscard]] std::vector<ContactPoint> collide(const Shape& a, const Pose& pa, const Shape& b, const Pose& pb,
                                                const CollisionLimits& limits = {});

// Faces of a box (6, +x -x +y -y +z -z) or convex hull (supporting planes found in vertex-index order, each the
// convex hull of its coplanar vertices); empty for other kinds and for a flat hull. A hull costs O(n^4) (every vertex
// triple tested against every vertex), paid once per geometry by to_shape (model validation and set_contact_model):
// measured on the debug build (-O1, sanitizers) for n points on a sphere, 1 ms at 8 vertices (12 faces), 19 ms at 32
// (60), 3.7 s at 128 (252) (brief M4-E14b), growing about as n^3.8: about 0.27 s at 64, near 15 minutes at 512.
// validate_shape refuses a hull above max_hull_vertices (InvalidModelError naming the geometry and the cap).
inline constexpr std::size_t max_hull_vertices = 64;
[[nodiscard]] std::vector<PolytopeFace> polytope_faces(const Shape& shape);

// Farthest point of the shape along a world direction (GJK support); the plane has none and throws.
[[nodiscard]] Eigen::Vector3d support(const Shape& shape, const Pose& pose, const Eigen::Vector3d& direction);

}  // namespace mechsim::engine
