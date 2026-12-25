#include "Meshing/Core/3D/General/SliverPerturber.h"

#include "Common/Exceptions/GeometryException.h"
#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Geometry/3D/Base/ISurface3D.h"
#include "Meshing/Core/3D/General/ElementGeometry3D.h"
#include "Meshing/Core/3D/General/RobustPredicates3D.h"
#include "Meshing/Core/3D/General/SurfaceNodeClassification.h"
#include "Meshing/Core/3D/General/SurfaceProjector.h"
#include "Meshing/Data/3D/SurfaceMesh3D.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "spdlog/spdlog.h"

#include <algorithm>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <utility>

namespace Meshing
{

namespace
{

// CGAL's Dihedral_angle_perturbation step, as a fraction of the distance from
// the vertex to its nearest neighbour.
constexpr double STEP_FRACTION = 0.05;

// Steps tried along the gradient, at 1, 2, ... GRADIENT_STEPS times the step.
constexpr int GRADIENT_STEPS = 10;

// Central-difference spacing of the gradient, as a fraction of that distance.
constexpr double GRADIENT_SPACING_FRACTION = 1e-3;

// A gradient whose tangential part is shorter than this fraction of it points
// mostly off the surface, and projecting the move back would barely shift the
// vertex.
constexpr double MINIMUM_TANGENTIAL_FRACTION = 0.5;

// Above every dihedral angle, so the first one compared replaces it.
constexpr double STRAIGHT_ANGLE_DEGREES = 180.0;

/// What every move reads and no move changes.
struct PerturbationContext
{
    const Geometry3D::GeometryCollection3D& geometry;
    SurfaceNodeClassification classification;
    double triangleAngleBoundDegrees;
    std::vector<std::vector<std::size_t>> tetrahedraByNode;
    std::vector<std::vector<std::size_t>> trianglesByNode;
};

/// The tetrahedra and surface triangles around one vertex, as they are before
/// it moves: a move must keep every orientation, and may lower a triangle's
/// smallest angle only while it stays at or above the surface angle bound.
struct Star
{
    std::vector<std::size_t> tetrahedra;
    std::vector<int> orientations;
    std::vector<std::size_t> triangles;
    std::vector<double> triangleFloors;
    double worstAngle = STRAIGHT_ANGLE_DEGREES;
    std::size_t worstTetrahedronIndex = 0;
    double nearestNeighbourDistance = std::numeric_limits<double>::max();
};

/// The surface a vertex moves along, and its unit normal there.
struct SurfaceConstraint
{
    const Geometry3D::ISurface3D& surface;
    Vector3D normal;
};

/// Where a movable vertex may go: anywhere without a constraint (an interior
/// vertex), along the surface with one.
struct Placement
{
    std::optional<SurfaceConstraint> constraint;
};

enum class VertexKind : std::size_t
{
    FIXED = 0,
    SURFACE = 1,
    INTERIOR = 2
};

using Tetrahedra = std::vector<std::array<NodeId, 4>>;
using Slivers = std::vector<std::pair<double, std::size_t>>;

PerturbationContext buildContext(const Geometry3D::GeometryCollection3D& geometry,
                                 const Topology3D::CompositeSurfaceCollection& composites,
                                 double triangleAngleBoundDegrees,
                                 const SurfaceMesh3D& mesh,
                                 const Tetrahedra& tetrahedra);
Slivers findSlivers(const SurfaceMesh3D& mesh, const Tetrahedra& tetrahedra, double sliverAngleDegrees);
VertexKind kindOf(NodeId nodeId, const SurfaceNodeClassification& classification);
bool tryToMove(NodeId nodeId, const PerturbationContext& context, SurfaceMesh3D& mesh, const Tetrahedra& tetrahedra);
void logSummary(const Slivers& initial,
                const Slivers& remaining,
                std::size_t moved,
                double sliverAngleDegrees,
                const Tetrahedra& tetrahedra,
                const SurfaceNodeClassification& classification);

} // namespace

void SliverPerturber::perturb(const Geometry3D::GeometryCollection3D& geometry,
                              const Topology3D::CompositeSurfaceCollection& composites,
                              SurfaceMesh3D& mesh,
                              const std::vector<std::array<NodeId, 4>>& tetrahedra,
                              const SurfaceMesh3DQualitySettings& quality)
{
    auto sliverAngleDegrees = quality.sliverDihedralAngleDegrees;
    auto passes = quality.sliverPerturbationPasses;
    if (!(sliverAngleDegrees > 0.0) || passes == 0) return;

    auto context = buildContext(geometry, composites, quality.minAngleDegrees, mesh, tetrahedra);
    auto initial = findSlivers(mesh, tetrahedra, sliverAngleDegrees);
    std::size_t moved = 0;
    for (std::size_t pass = 0; pass < passes; ++pass)
    {
        bool changed = false;
        for (auto& sliver : findSlivers(mesh, tetrahedra, sliverAngleDegrees))
            for (auto nodeId : tetrahedra[sliver.second])
            {
                if (!tryToMove(nodeId, context, mesh, tetrahedra)) continue;
                ++moved;
                changed = true;
                break;
            }
        if (!changed) break;
    }
    logSummary(initial, findSlivers(mesh, tetrahedra, sliverAngleDegrees), moved, sliverAngleDegrees, tetrahedra,
               context.classification);
}

namespace
{

/// The tetrahedron's corners, with nodeId standing at position.
std::array<Point3D, 4> pointsWithVertexAt(const std::array<NodeId, 4>& tetrahedron,
                                          const SurfaceMesh3D& mesh,
                                          NodeId nodeId,
                                          const Point3D& position)
{
    std::array<Point3D, 4> points;
    for (std::size_t corner = 0; corner < 4; ++corner)
        points[corner] = tetrahedron[corner] == nodeId ? position : mesh.nodes[tetrahedron[corner].value()];
    return points;
}

std::array<Point3D, 3> pointsWithVertexAt(const std::array<NodeId, 3>& triangle,
                                          const SurfaceMesh3D& mesh,
                                          NodeId nodeId,
                                          const Point3D& position)
{
    std::array<Point3D, 3> points;
    for (std::size_t corner = 0; corner < 3; ++corner)
        points[corner] = triangle[corner] == nodeId ? position : mesh.nodes[triangle[corner].value()];
    return points;
}

int orientationOf(const std::array<Point3D, 4>& points)
{
    return RobustPredicates3D::orientationSign(points[0], points[1], points[2], points[3]);
}

PerturbationContext buildContext(const Geometry3D::GeometryCollection3D& geometry,
                                 const Topology3D::CompositeSurfaceCollection& composites,
                                 double triangleAngleBoundDegrees,
                                 const SurfaceMesh3D& mesh,
                                 const Tetrahedra& tetrahedra)
{
    PerturbationContext context{geometry, SurfaceNodeClassification::of(mesh, composites), triangleAngleBoundDegrees,
                                std::vector<std::vector<std::size_t>>(mesh.nodes.size()),
                                std::vector<std::vector<std::size_t>>(mesh.nodes.size())};
    for (std::size_t index = 0; index < tetrahedra.size(); ++index)
        for (auto nodeId : tetrahedra[index])
            context.tetrahedraByNode[nodeId.value()].push_back(index);
    for (std::size_t index = 0; index < mesh.triangles.size(); ++index)
        for (auto nodeId : mesh.triangles[index])
            context.trianglesByNode[nodeId.value()].push_back(index);
    return context;
}

/// The tetrahedra below the bound, worst first, ties in element order.
Slivers findSlivers(const SurfaceMesh3D& mesh, const Tetrahedra& tetrahedra, double sliverAngleDegrees)
{
    Slivers slivers;
    for (std::size_t index = 0; index < tetrahedra.size(); ++index)
    {
        auto angle = ElementGeometry3D::computeMinimumDihedralAngle(tetrahedra[index], mesh.nodes);
        if (angle < sliverAngleDegrees) slivers.emplace_back(angle, index);
    }
    std::sort(slivers.begin(), slivers.end());
    return slivers;
}

VertexKind kindOf(NodeId nodeId, const SurfaceNodeClassification& classification)
{
    if (classification.fixedNodeIds.contains(nodeId)) return VertexKind::FIXED;
    if (classification.nodeToFace.contains(nodeId)) return VertexKind::SURFACE;
    return VertexKind::INTERIOR;
}

Star describeStar(NodeId nodeId, const PerturbationContext& context, const SurfaceMesh3D& mesh, const Tetrahedra& tetrahedra)
{
    Star star;
    star.tetrahedra = context.tetrahedraByNode[nodeId.value()];
    star.triangles = context.trianglesByNode[nodeId.value()];
    auto& point = mesh.nodes[nodeId.value()];
    for (auto index : star.tetrahedra)
    {
        star.orientations.push_back(orientationOf(pointsWithVertexAt(tetrahedra[index], mesh, nodeId, point)));
        auto angle = ElementGeometry3D::computeMinimumDihedralAngle(tetrahedra[index], mesh.nodes);
        if (angle < star.worstAngle)
        {
            star.worstAngle = angle;
            star.worstTetrahedronIndex = index;
        }
        for (auto otherId : tetrahedra[index])
            if (otherId != nodeId)
                star.nearestNeighbourDistance = std::min(star.nearestNeighbourDistance, (mesh.nodes[otherId.value()] - point).norm());
    }
    for (auto index : star.triangles)
    {
        auto angle = ElementGeometry3D::computeMinimumTriangleAngle(pointsWithVertexAt(mesh.triangles[index], mesh, nodeId, point));
        star.triangleFloors.push_back(std::min(angle, context.triangleAngleBoundDegrees));
    }
    return star;
}

/// The smallest dihedral angle of the tetrahedra around nodeId were it moved
/// to candidate. nullopt rejects the move: it would invert one of those
/// tetrahedra, or push one of the surface triangles around nodeId below its
/// floor.
std::optional<double> worstAngleWithVertexAt(NodeId nodeId,
                                             const Point3D& candidate,
                                             const Star& star,
                                             const SurfaceMesh3D& mesh,
                                             const Tetrahedra& tetrahedra)
{
    auto worst = STRAIGHT_ANGLE_DEGREES;
    for (std::size_t position = 0; position < star.tetrahedra.size(); ++position)
    {
        auto points = pointsWithVertexAt(tetrahedra[star.tetrahedra[position]], mesh, nodeId, candidate);
        if (orientationOf(points) != star.orientations[position]) return std::nullopt;
        worst = std::min(worst, ElementGeometry3D::computeMinimumDihedralAngle(points));
    }
    for (std::size_t position = 0; position < star.triangles.size(); ++position)
    {
        auto points = pointsWithVertexAt(mesh.triangles[star.triangles[position]], mesh, nodeId, candidate);
        if (ElementGeometry3D::computeMinimumTriangleAngle(points) < star.triangleFloors[position]) return std::nullopt;
    }
    return worst;
}

/// The gradient of the worst tetrahedron's smallest dihedral angle with
/// respect to nodeId's position, by central differences.
Vector3D gradientOfWorstAngle(NodeId nodeId, const Star& star, const SurfaceMesh3D& mesh, const Tetrahedra& tetrahedra)
{
    auto& tetrahedron = tetrahedra[star.worstTetrahedronIndex];
    auto& original = mesh.nodes[nodeId.value()];
    auto spacing = GRADIENT_SPACING_FRACTION * star.nearestNeighbourDistance;
    Vector3D gradient;
    for (int axis = 0; axis < 3; ++axis)
    {
        Point3D forward = original;
        forward[axis] += spacing;
        Point3D backward = forward;
        backward[axis] -= 2.0 * spacing;
        auto forwardAngle = ElementGeometry3D::computeMinimumDihedralAngle(pointsWithVertexAt(tetrahedron, mesh, nodeId, forward));
        auto backwardAngle = ElementGeometry3D::computeMinimumDihedralAngle(pointsWithVertexAt(tetrahedron, mesh, nodeId, backward));
        gradient[axis] = (forwardAngle - backwardAngle) / (2.0 * spacing);
    }
    return gradient;
}

/// nullopt when nodeId may not move: it is fixed, or its surface has no
/// normal where it stands.
std::optional<Placement> placementOf(NodeId nodeId, const PerturbationContext& context, const SurfaceMesh3D& mesh)
{
    auto kind = kindOf(nodeId, context.classification);
    if (kind == VertexKind::FIXED) return std::nullopt;
    if (kind == VertexKind::INTERIOR) return Placement{};

    auto& faceId = context.classification.nodeToFace.at(nodeId);
    auto surface = context.geometry.getSurface(faceId);
    if (!surface) OPENLOOM_THROW_ENTITY_NOT_FOUND("Surface", faceId);
    auto parameters = surface->projectPointToUnderlyingSurface(mesh.nodes[nodeId.value()]);
    if (!parameters) return std::nullopt;
    auto normal = surface->getNormal(parameters->x(), parameters->y());
    if (!normal) return std::nullopt;
    return Placement{SurfaceConstraint{*surface, *normal}};
}

/// The unit vector along direction, less its part along the surface normal
/// for a surface vertex; nullopt when too little of it is left.
std::optional<Vector3D> tangentDirection(const Vector3D& direction, const Placement& placement)
{
    if (!placement.constraint) return direction.normalized();
    auto& normal = placement.constraint->normal;
    Vector3D tangent = direction - direction.dot(normal) * normal;
    if (tangent.norm() < MINIMUM_TANGENTIAL_FRACTION * direction.norm()) return std::nullopt;
    return tangent.normalized();
}

/// point itself for an interior vertex, its projection onto the surface for a
/// surface vertex; nullopt when the projection fails.
std::optional<Point3D> projectOntoAllowedSurface(const Point3D& point, const Placement& placement)
{
    if (!placement.constraint) return point;
    return SurfaceProjector::projectToSurface(point, placement.constraint->surface);
}

std::vector<Point3D> gradientCandidates(const Point3D& start, const Vector3D& gradient, double step, const Placement& placement)
{
    std::vector<Point3D> candidates;
    if (!(gradient.norm() > 0.0)) return candidates;
    auto direction = tangentDirection(gradient, placement);
    if (!direction) return candidates;
    for (int multiple = 1; multiple <= GRADIENT_STEPS; ++multiple)
        if (auto candidate = projectOntoAllowedSurface(start + *direction * step * multiple, placement))
            candidates.push_back(*candidate);
    return candidates;
}

/// The best of the candidates that improves on the star's worst angle.
std::optional<Point3D> bestCandidate(NodeId nodeId,
                                     const std::vector<Point3D>& candidates,
                                     const Star& star,
                                     const SurfaceMesh3D& mesh,
                                     const Tetrahedra& tetrahedra)
{
    std::optional<Point3D> best;
    auto bestAngle = star.worstAngle;
    for (auto& candidate : candidates)
    {
        auto angle = worstAngleWithVertexAt(nodeId, candidate, star, mesh, tetrahedra);
        if (!angle || !(*angle > bestAngle)) continue;
        bestAngle = *angle;
        best = candidate;
    }
    return best;
}

/// Moves nodeId to the best candidate along its gradient. False when it cannot
/// move or no candidate improves.
bool tryToMove(NodeId nodeId, const PerturbationContext& context, SurfaceMesh3D& mesh, const Tetrahedra& tetrahedra)
{
    auto placement = placementOf(nodeId, context, mesh);
    if (!placement) return false;

    auto star = describeStar(nodeId, context, mesh, tetrahedra);
    auto start = mesh.nodes[nodeId.value()];
    auto step = STEP_FRACTION * star.nearestNeighbourDistance;
    auto gradient = gradientOfWorstAngle(nodeId, star, mesh, tetrahedra);
    auto best = bestCandidate(nodeId, gradientCandidates(start, gradient, step, *placement), star, mesh, tetrahedra);
    if (!best) return false;
    mesh.nodes[nodeId.value()] = *best;
    return true;
}

void logSummary(const Slivers& initial,
                const Slivers& remaining,
                std::size_t moved,
                double sliverAngleDegrees,
                const Tetrahedra& tetrahedra,
                const SurfaceNodeClassification& classification)
{
    std::map<std::array<int, 3>, int> remainingByKinds;
    for (auto& sliver : remaining)
    {
        std::array<int, 3> kinds{};
        for (auto nodeId : tetrahedra[sliver.second])
            ++kinds[static_cast<std::size_t>(kindOf(nodeId, classification))];
        ++remainingByKinds[kinds];
    }
    std::string breakdown;
    for (auto& [kinds, count] : remainingByKinds)
        breakdown += fmt::format(" {}x{}/{}/{}", count, kinds[0], kinds[1], kinds[2]);
    spdlog::info("SliverPerturber: {} moves; slivers below {} degrees {} -> {}, worst {:.3f} -> {:.3f} degrees; "
                 "remaining by fixed/surface/interior vertices:{}",
                 moved, sliverAngleDegrees, initial.size(), remaining.size(),
                 initial.empty() ? sliverAngleDegrees : initial.front().first,
                 remaining.empty() ? sliverAngleDegrees : remaining.front().first, breakdown);
}

} // namespace

} // namespace Meshing
