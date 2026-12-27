#include "Meshing/Core/3D/General/SurfaceMeshSmoother.h"

#include "Common/Types.h"
#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Geometry/3D/Base/ISurface3D.h"
#include "Meshing/Core/3D/General/ElementGeometry3D.h"
#include "Meshing/Core/3D/General/SurfaceNodeClassification.h"
#include "Meshing/Core/3D/General/SurfaceProjector.h"
#include "Meshing/Core/3D/General/TetrahedronQualityGuard.h"
#include "Meshing/Data/3D/SurfaceMesh3D.h"

#include <algorithm>
#include <array>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace Meshing
{

namespace
{

std::unordered_map<NodeId, std::unordered_set<NodeId>> buildAdjacency(const SurfaceMesh3D& mesh)
{
    std::unordered_map<NodeId, std::unordered_set<NodeId>> adjacency;
    for (const auto& triangle : mesh.triangles)
    {
        for (size_t i = 0; i < 3; ++i)
        {
            auto node0 = triangle[i];
            auto node1 = triangle[(i + 1) % 3];
            adjacency[node0].insert(node1);
            adjacency[node1].insert(node0);
        }
    }
    return adjacency;
}

/// What a sweep needs to know about the mesh that moving nodes does not
/// change: who neighbors whom, which nodes are pinned in place, and
/// which CAD surface each node is re-projected onto. Built once, read by
/// every sweep.
struct SurfaceNeighborhood
{
    std::unordered_map<NodeId, std::unordered_set<NodeId>> adjacency;
    SurfaceNodeClassification classification;
};

SurfaceNeighborhood buildNeighborhood(const SurfaceMesh3D& mesh,
                                      const Topology3D::CompositeSurfaceCollection& composites)
{
    return SurfaceNeighborhood{buildAdjacency(mesh), SurfaceNodeClassification::of(mesh, composites)};
}

// One Laplacian sweep: every movable node goes to the centroid of its
// neighbors, re-projected onto its own surface. The result is a proposal
// rather than a move, because it is read off the positions the mesh had when
// the sweep started -- every node moves against the same input, and none of
// them against a neighbor that has already moved.
//
// A node stays where it is when it is pinned to a CAD curve, when no surface
// claims it, or when the projection fails.
std::vector<Point3D> proposeSmoothedPositions(const Geometry3D::GeometryCollection3D& geometry,
                                              const SurfaceMesh3D& mesh,
                                              const SurfaceNeighborhood& neighborhood)
{
    auto proposed = mesh.nodes;

    for (const auto& [nodeId, neighbors] : neighborhood.adjacency)
    {
        if (neighborhood.classification.fixedNodeIds.count(nodeId) || neighbors.empty())
            continue;

        auto faceEntry = neighborhood.classification.nodeToFace.find(nodeId);
        if (faceEntry == neighborhood.classification.nodeToFace.end())
            continue;

        auto surface = geometry.getSurface(faceEntry->second);
        if (!surface)
            continue;

        Point3D centroid = Point3D::Zero();
        for (auto neighborId : neighbors)
            centroid += mesh.nodes[neighborId.value()];
        centroid /= static_cast<double>(neighbors.size());

        auto projected = SurfaceProjector::projectToSurface(centroid, *surface);
        if (projected)
            proposed[nodeId.value()] = *projected;
    }

    return proposed;
}

std::array<Point3D, 3> cornerPoints(const std::array<NodeId, 3>& triangle, const std::vector<Point3D>& nodes)
{
    return {nodes[triangle[0].value()], nodes[triangle[1].value()], nodes[triangle[2].value()]};
}

double worstTriangleAngle(const SurfaceMesh3D& mesh)
{
    auto worst = std::numeric_limits<double>::infinity();
    for (const auto& triangle : mesh.triangles)
        worst = std::min(worst, ElementGeometry3D::computeMinimumTriangleAngle(cornerPoints(triangle, mesh.nodes)));
    return worst;
}

// Puts back the nodes of every triangle the proposal would leave with a
// smaller angle than it had and than the worst triangle had, so a sweep never
// lowers the mesh's worst angle. Returns whether it put any node back.
bool revertTriangleWorseningMoves(const SurfaceMesh3D& mesh, double worstAngle, std::vector<Point3D>& proposed)
{
    bool reverted = false;
    for (const auto& triangle : mesh.triangles)
    {
        auto after = ElementGeometry3D::computeMinimumTriangleAngle(cornerPoints(triangle, proposed));
        if (after >= worstAngle) continue;
        if (after >= ElementGeometry3D::computeMinimumTriangleAngle(cornerPoints(triangle, mesh.nodes))) continue;

        for (auto nodeId : triangle)
        {
            if (proposed[nodeId.value()] == mesh.nodes[nodeId.value()]) continue;
            proposed[nodeId.value()] = mesh.nodes[nodeId.value()];
            reverted = true;
        }
    }
    return reverted;
}

} // namespace

void SurfaceMeshSmoother::smooth(const Geometry3D::GeometryCollection3D& geometry,
                                 const Topology3D::CompositeSurfaceCollection& composites,
                                 SurfaceMesh3D& mesh,
                                 std::size_t iterations,
                                 const std::vector<std::array<NodeId, 4>>& tetrahedra,
                                 double sliverAngleDegrees)
{
    if (mesh.nodes.empty() || iterations == 0)
        return;

    auto neighborhood = buildNeighborhood(mesh, composites);
    TetrahedronQualityGuard tetrahedronGuard(tetrahedra, sliverAngleDegrees);

    // Each iteration is a proposal that two checks then veto moves out of:
    // the tetrahedra and the surface triangles. Putting a node back for one
    // can change what the other sees, so both run until neither puts any
    // node back. A node put back never moves again, so this ends.
    for (size_t iteration = 0; iteration < iterations; ++iteration)
    {
        auto proposed = proposeSmoothedPositions(geometry, mesh, neighborhood);
        auto worstAngle = worstTriangleAngle(mesh);
        bool reverted = true;
        while (reverted)
        {
            reverted = tetrahedronGuard.revertWorseningMoves(mesh.nodes, proposed);
            reverted = revertTriangleWorseningMoves(mesh, worstAngle, proposed) || reverted;
        }
        mesh.nodes = std::move(proposed);
    }
}

} // namespace Meshing
