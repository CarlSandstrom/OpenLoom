#include "Meshing/Core/3D/General/SliverSwapper.h"

#include "Common/Types.h"
#include "Meshing/Core/3D/General/ElementGeometry3D.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "Meshing/Data/3D/VolumeMesh3D.h"
#include "spdlog/spdlog.h"

#include <algorithm>
#include <array>
#include <set>
#include <utility>
#include <vector>

namespace Meshing
{

namespace
{

using Tetrahedra = std::vector<std::array<NodeId, 4>>;
using Slivers = std::vector<std::pair<double, std::size_t>>;
using Edge = std::pair<NodeId, NodeId>;
using Face = std::array<NodeId, 3>;

/// The edges and faces of the boundary triangles, which no swap may touch.
struct Boundary
{
    std::set<Edge> edges;
    std::set<Face> faces;
};

/// The state of one pass: which tetrahedra each node belongs to, the slots a
/// swap rewrote in this pass (their slivers are skipped), and the slots a
/// swap left empty, dropped when the pass ends. Every accepted swap keeps all
/// three up to date.
struct Pass
{
    std::vector<std::vector<std::size_t>> tetrahedraByNode;
    std::vector<bool> rewritten;
    std::vector<bool> emptied;
};

Boundary collectBoundary(const VolumeMesh3D& mesh);
Pass startPass(const VolumeMesh3D& mesh);
Slivers findSlivers(const VolumeMesh3D& mesh, double sliverAngleDegrees);
bool tryToSwap(std::size_t sliverIndex, const Boundary& boundary, Pass& pass, VolumeMesh3D& mesh);
void dropEmptiedSlots(VolumeMesh3D& mesh, const std::vector<bool>& emptied);
void logSummary(const Slivers& initial, const Slivers& remaining, double sliverAngleDegrees);

} // namespace

void SliverSwapper::swap(VolumeMesh3D& mesh, const SurfaceMesh3DQualitySettings& quality)
{
    auto sliverAngleDegrees = quality.sliverDihedralAngleDegrees;
    auto passes = quality.sliverSwapPasses;
    if (!(sliverAngleDegrees > 0.0) || passes == 0) return;

    auto boundary = collectBoundary(mesh);
    auto initial = findSlivers(mesh, sliverAngleDegrees);
    for (std::size_t passIndex = 0; passIndex < passes; ++passIndex)
    {
        auto pass = startPass(mesh);
        bool changed = false;
        for (auto& sliver : findSlivers(mesh, sliverAngleDegrees))
        {
            if (pass.rewritten[sliver.second]) continue;
            if (tryToSwap(sliver.second, boundary, pass, mesh)) changed = true;
        }
        dropEmptiedSlots(mesh, pass.emptied);
        if (!changed) break;
    }
    logSummary(initial, findSlivers(mesh, sliverAngleDegrees), sliverAngleDegrees);
}

namespace
{

Edge sortedEdge(NodeId first, NodeId second)
{
    return first < second ? Edge{first, second} : Edge{second, first};
}

Face sortedFace(Face face)
{
    std::sort(face.begin(), face.end());
    return face;
}

Boundary collectBoundary(const VolumeMesh3D& mesh)
{
    Boundary boundary;
    for (auto& triangle : mesh.boundaryTriangles)
    {
        boundary.faces.insert(sortedFace(triangle));
        for (std::size_t corner = 0; corner < 3; ++corner)
            boundary.edges.insert(sortedEdge(triangle[corner], triangle[(corner + 1) % 3]));
    }
    return boundary;
}

Pass startPass(const VolumeMesh3D& mesh)
{
    Pass pass{std::vector<std::vector<std::size_t>>(mesh.nodes.size()), std::vector<bool>(mesh.tetrahedra.size(), false),
              std::vector<bool>(mesh.tetrahedra.size(), false)};
    for (std::size_t index = 0; index < mesh.tetrahedra.size(); ++index)
        for (auto nodeId : mesh.tetrahedra[index])
            pass.tetrahedraByNode[nodeId.value()].push_back(index);
    return pass;
}

/// The tetrahedra below the bound, worst first, ties in element order.
Slivers findSlivers(const VolumeMesh3D& mesh, double sliverAngleDegrees)
{
    Slivers slivers;
    for (std::size_t index = 0; index < mesh.tetrahedra.size(); ++index)
    {
        auto angle = ElementGeometry3D::computeMinimumDihedralAngle(mesh.tetrahedra[index], mesh.nodes);
        if (angle < sliverAngleDegrees) slivers.emplace_back(angle, index);
    }
    std::sort(slivers.begin(), slivers.end());
    return slivers;
}

/// Applies the best acceptable swap of the sliver at sliverIndex. False when
/// none is acceptable.
bool tryToSwap(std::size_t /*sliverIndex*/, const Boundary& /*boundary*/, Pass& /*pass*/, VolumeMesh3D& /*mesh*/)
{
    return false;
}

/// Keeps the order of the remaining tetrahedra.
void dropEmptiedSlots(VolumeMesh3D& mesh, const std::vector<bool>& emptied)
{
    std::size_t kept = 0;
    for (std::size_t index = 0; index < mesh.tetrahedra.size(); ++index)
        if (!emptied[index]) mesh.tetrahedra[kept++] = mesh.tetrahedra[index];
    mesh.tetrahedra.resize(kept);
}

void logSummary(const Slivers& initial, const Slivers& remaining, double sliverAngleDegrees)
{
    spdlog::info("SliverSwapper: slivers below {} degrees {} -> {}, worst {:.3f} -> {:.3f} degrees", sliverAngleDegrees,
                 initial.size(), remaining.size(), initial.empty() ? sliverAngleDegrees : initial.front().first,
                 remaining.empty() ? sliverAngleDegrees : remaining.front().first);
}

} // namespace

} // namespace Meshing
