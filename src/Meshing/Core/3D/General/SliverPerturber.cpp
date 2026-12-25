#include "Meshing/Core/3D/General/SliverPerturber.h"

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
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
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
constexpr double MINIMUM_TANGENTIAL_LENGTH = 0.5;

/// What every move consults and no move changes.
struct Neighbourhood
{
    const Geometry3D::GeometryCollection3D& geometry;
    SurfaceNodeClassification classification;
    double triangleAngleDegrees;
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
    double worstAngle;
    std::size_t worstTetrahedron;
    double nearestDistance;
};

enum class VertexKind
{
    FIXED,
    SURFACE,
    INTERIOR
};

Neighbourhood buildNeighbourhood(const Geometry3D::GeometryCollection3D& geometry,
                                 const Topology3D::CompositeSurfaceCollection& composites,
                                 double triangleAngleDegrees,
                                 const SurfaceMesh3D& mesh,
                                 const std::vector<std::array<NodeId, 4>>& tetrahedra);
std::vector<std::pair<double, std::size_t>> findSlivers(const SurfaceMesh3D& mesh,
                                                        const std::vector<std::array<NodeId, 4>>& tetrahedra,
                                                        double sliverAngleDegrees);
VertexKind kindOf(NodeId nodeId, const SurfaceNodeClassification& classification);
bool tryToMove(NodeId nodeId,
               const Neighbourhood& neighbourhood,
               SurfaceMesh3D& mesh,
               const std::vector<std::array<NodeId, 4>>& tetrahedra);
void logSummary(const std::vector<std::pair<double, std::size_t>>& initial,
                const std::vector<std::pair<double, std::size_t>>& remaining,
                std::size_t moved,
                double sliverAngleDegrees,
                const std::vector<std::array<NodeId, 4>>& tetrahedra,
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
    if (!(sliverAngleDegrees > 0.0) || passes == 0 || tetrahedra.empty()) return;

    auto neighbourhood = buildNeighbourhood(geometry, composites, quality.minAngleDegrees, mesh, tetrahedra);
    auto initial = findSlivers(mesh, tetrahedra, sliverAngleDegrees);
    std::size_t moved = 0;
    for (std::size_t pass = 0; pass < passes; ++pass)
    {
        bool changed = false;
        for (auto [angle, tetrahedronIndex] : findSlivers(mesh, tetrahedra, sliverAngleDegrees))
            for (auto nodeId : tetrahedra[tetrahedronIndex])
            {
                if (!tryToMove(nodeId, neighbourhood, mesh, tetrahedra)) continue;
                ++moved;
                changed = true;
                break;
            }
        if (!changed) break;
    }
    logSummary(initial, findSlivers(mesh, tetrahedra, sliverAngleDegrees), moved, sliverAngleDegrees, tetrahedra,
               neighbourhood.classification);
}

namespace
{

std::array<Point3D, 4> pointsOf(const std::array<NodeId, 4>& tetrahedron, const SurfaceMesh3D& mesh)
{
    return {mesh.nodes[tetrahedron[0].value()], mesh.nodes[tetrahedron[1].value()],
            mesh.nodes[tetrahedron[2].value()], mesh.nodes[tetrahedron[3].value()]};
}

double minimumDihedralAngle(const std::array<NodeId, 4>& tetrahedron, const SurfaceMesh3D& mesh)
{
    return ElementGeometry3D::computeMinimumDihedralAngle(pointsOf(tetrahedron, mesh));
}

int orientationOf(const std::array<NodeId, 4>& tetrahedron, const SurfaceMesh3D& mesh)
{
    auto points = pointsOf(tetrahedron, mesh);
    return RobustPredicates3D::orientationSign(points[0], points[1], points[2], points[3]);
}

double minimumTriangleAngle(const std::array<NodeId, 3>& triangle, const SurfaceMesh3D& mesh)
{
    double minimum = 180.0;
    for (std::size_t corner = 0; corner < 3; ++corner)
    {
        auto& apex = mesh.nodes[triangle[corner].value()];
        Vector3D side0 = mesh.nodes[triangle[(corner + 1) % 3].value()] - apex;
        Vector3D side1 = mesh.nodes[triangle[(corner + 2) % 3].value()] - apex;
        auto cosine = std::clamp(side0.normalized().dot(side1.normalized()), -1.0, 1.0);
        minimum = std::min(minimum, std::acos(cosine) * 180.0 / std::numbers::pi);
    }
    return minimum;
}

Neighbourhood buildNeighbourhood(const Geometry3D::GeometryCollection3D& geometry,
                                 const Topology3D::CompositeSurfaceCollection& composites,
                                 double triangleAngleDegrees,
                                 const SurfaceMesh3D& mesh,
                                 const std::vector<std::array<NodeId, 4>>& tetrahedra)
{
    Neighbourhood neighbourhood{geometry, SurfaceNodeClassification::of(mesh, composites), triangleAngleDegrees,
                                std::vector<std::vector<std::size_t>>(mesh.nodes.size()),
                                std::vector<std::vector<std::size_t>>(mesh.nodes.size())};
    for (std::size_t index = 0; index < tetrahedra.size(); ++index)
        for (auto nodeId : tetrahedra[index])
            neighbourhood.tetrahedraByNode[nodeId.value()].push_back(index);
    for (std::size_t index = 0; index < mesh.triangles.size(); ++index)
        for (auto nodeId : mesh.triangles[index])
            neighbourhood.trianglesByNode[nodeId.value()].push_back(index);
    return neighbourhood;
}

/// The tetrahedra below the bound, worst first, ties in element order.
std::vector<std::pair<double, std::size_t>> findSlivers(const SurfaceMesh3D& mesh,
                                                        const std::vector<std::array<NodeId, 4>>& tetrahedra,
                                                        double sliverAngleDegrees)
{
    std::vector<std::pair<double, std::size_t>> slivers;
    for (std::size_t index = 0; index < tetrahedra.size(); ++index)
    {
        auto angle = minimumDihedralAngle(tetrahedra[index], mesh);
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

Star describeStar(NodeId nodeId,
                  const Neighbourhood& neighbourhood,
                  const SurfaceMesh3D& mesh,
                  const std::vector<std::array<NodeId, 4>>& tetrahedra)
{
    Star star{neighbourhood.tetrahedraByNode[nodeId.value()], {}, neighbourhood.trianglesByNode[nodeId.value()], {}, 180.0, 0, std::numeric_limits<double>::max()};
    auto& point = mesh.nodes[nodeId.value()];
    for (auto index : star.tetrahedra)
    {
        star.orientations.push_back(orientationOf(tetrahedra[index], mesh));
        auto angle = minimumDihedralAngle(tetrahedra[index], mesh);
        if (angle < star.worstAngle)
        {
            star.worstAngle = angle;
            star.worstTetrahedron = index;
        }
        for (auto otherId : tetrahedra[index])
            if (otherId != nodeId) star.nearestDistance = std::min(star.nearestDistance, (mesh.nodes[otherId.value()] - point).norm());
    }
    for (auto index : star.triangles)
        star.triangleFloors.push_back(
            std::min(minimumTriangleAngle(mesh.triangles[index], mesh), neighbourhood.triangleAngleDegrees));
    return star;
}

/// The smallest dihedral angle around nodeId with it at candidate, or nullopt
/// when that inverts a tetrahedron or pushes a surface triangle below its floor.
std::optional<double> evaluate(NodeId nodeId,
                               const Point3D& candidate,
                               const Star& star,
                               SurfaceMesh3D& mesh,
                               const std::vector<std::array<NodeId, 4>>& tetrahedra)
{
    auto original = mesh.nodes[nodeId.value()];
    mesh.nodes[nodeId.value()] = candidate;
    std::optional<double> worst = 180.0;
    for (std::size_t position = 0; position < star.tetrahedra.size() && worst; ++position)
    {
        auto& tetrahedron = tetrahedra[star.tetrahedra[position]];
        if (orientationOf(tetrahedron, mesh) != star.orientations[position]) worst.reset();
        else
            worst = std::min(*worst, minimumDihedralAngle(tetrahedron, mesh));
    }
    for (std::size_t position = 0; position < star.triangles.size() && worst; ++position)
        if (minimumTriangleAngle(mesh.triangles[star.triangles[position]], mesh) < star.triangleFloors[position])
            worst.reset();
    mesh.nodes[nodeId.value()] = original;
    return worst;
}

/// The gradient of the worst tetrahedron's smallest dihedral angle with
/// respect to nodeId's position, by central differences.
Vector3D gradientOfWorstAngle(NodeId nodeId,
                              const Star& star,
                              SurfaceMesh3D& mesh,
                              const std::vector<std::array<NodeId, 4>>& tetrahedra)
{
    auto& tetrahedron = tetrahedra[star.worstTetrahedron];
    auto original = mesh.nodes[nodeId.value()];
    auto spacing = GRADIENT_SPACING_FRACTION * star.nearestDistance;
    Vector3D gradient;
    for (int axis = 0; axis < 3; ++axis)
    {
        mesh.nodes[nodeId.value()] = original;
        mesh.nodes[nodeId.value()][axis] += spacing;
        auto forward = minimumDihedralAngle(tetrahedron, mesh);
        mesh.nodes[nodeId.value()][axis] -= 2.0 * spacing;
        auto backward = minimumDihedralAngle(tetrahedron, mesh);
        gradient[axis] = (forward - backward) / (2.0 * spacing);
    }
    mesh.nodes[nodeId.value()] = original;
    return gradient;
}

/// Where a vertex may go: anywhere for an interior vertex, back onto its
/// surface for a surface vertex. normal is set for a surface vertex only.
struct Placement
{
    const Geometry3D::ISurface3D* surface;
    std::optional<Vector3D> normal;
};

std::optional<Placement> placementOf(NodeId nodeId, const Neighbourhood& neighbourhood, const SurfaceMesh3D& mesh)
{
    auto kind = kindOf(nodeId, neighbourhood.classification);
    if (kind == VertexKind::FIXED) return std::nullopt;
    if (kind == VertexKind::INTERIOR) return Placement{nullptr, std::nullopt};

    auto surface = neighbourhood.geometry.getSurface(neighbourhood.classification.nodeToFace.at(nodeId));
    if (!surface) return std::nullopt;
    auto parameters = surface->projectPointToUnderlyingSurface(mesh.nodes[nodeId.value()]);
    if (!parameters) return std::nullopt;
    auto normal = surface->getNormal(parameters->x(), parameters->y());
    if (!normal) return std::nullopt;
    return Placement{surface, normal};
}

/// direction with the part along the surface normal removed, for a surface
/// vertex; nullopt when too little of it is left.
std::optional<Vector3D> tangential(const Vector3D& direction, const Placement& placement)
{
    if (!placement.normal) return direction.normalized();
    Vector3D tangent = direction - direction.dot(*placement.normal) * *placement.normal;
    if (tangent.norm() < MINIMUM_TANGENTIAL_LENGTH * direction.norm()) return std::nullopt;
    return tangent.normalized();
}

std::optional<Point3D> place(const Point3D& point, const Placement& placement)
{
    if (!placement.surface) return point;
    return SurfaceProjector::projectToSurface(point, *placement.surface);
}

/// The best of the candidates that improves on the star's worst angle.
std::optional<Point3D> bestCandidate(NodeId nodeId,
                                     const std::vector<Point3D>& candidates,
                                     const Star& star,
                                     SurfaceMesh3D& mesh,
                                     const std::vector<std::array<NodeId, 4>>& tetrahedra)
{
    std::optional<Point3D> best;
    auto bestAngle = star.worstAngle;
    for (auto& candidate : candidates)
    {
        auto angle = evaluate(nodeId, candidate, star, mesh, tetrahedra);
        if (!angle || !(*angle > bestAngle)) continue;
        bestAngle = *angle;
        best = candidate;
    }
    return best;
}

std::vector<Point3D> gradientCandidates(const Point3D& start, const Vector3D& gradient, double step, const Placement& placement)
{
    std::vector<Point3D> candidates;
    if (!(gradient.norm() > 0.0)) return candidates;
    auto direction = tangential(gradient, placement);
    if (!direction) return candidates;
    for (int multiple = 1; multiple <= GRADIENT_STEPS; ++multiple)
        if (auto candidate = place(start + *direction * step * multiple, placement)) candidates.push_back(*candidate);
    return candidates;
}

/// Moves nodeId to the best candidate along its gradient. False when it cannot
/// move or no candidate improves.
bool tryToMove(NodeId nodeId,
               const Neighbourhood& neighbourhood,
               SurfaceMesh3D& mesh,
               const std::vector<std::array<NodeId, 4>>& tetrahedra)
{
    auto placement = placementOf(nodeId, neighbourhood, mesh);
    if (!placement || neighbourhood.tetrahedraByNode[nodeId.value()].empty()) return false;

    auto star = describeStar(nodeId, neighbourhood, mesh, tetrahedra);
    auto start = mesh.nodes[nodeId.value()];
    auto step = STEP_FRACTION * star.nearestDistance;
    auto gradient = gradientOfWorstAngle(nodeId, star, mesh, tetrahedra);
    auto best = bestCandidate(nodeId, gradientCandidates(start, gradient, step, *placement), star, mesh, tetrahedra);
    if (!best) return false;
    mesh.nodes[nodeId.value()] = *best;
    return true;
}

void logSummary(const std::vector<std::pair<double, std::size_t>>& initial,
                const std::vector<std::pair<double, std::size_t>>& remaining,
                std::size_t moved,
                double sliverAngleDegrees,
                const std::vector<std::array<NodeId, 4>>& tetrahedra,
                const SurfaceNodeClassification& classification)
{
    std::map<std::array<int, 3>, int> remainingByKinds;
    for (auto [angle, index] : remaining)
    {
        std::array<int, 3> kinds{};
        for (auto nodeId : tetrahedra[index])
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
