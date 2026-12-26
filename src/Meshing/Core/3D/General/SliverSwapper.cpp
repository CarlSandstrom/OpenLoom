#include "Meshing/Core/3D/General/SliverSwapper.h"

#include "Common/Exceptions/MeshException.h"
#include "Common/Types.h"
#include "Meshing/Connectivity/EdgeKey.h"
#include "Meshing/Connectivity/FaceKey.h"
#include "Meshing/Core/3D/General/ElementGeometry3D.h"
#include "Meshing/Core/3D/General/RobustPredicates3D.h"
#include "Meshing/Core/3D/General/SliverFinder.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "Meshing/Data/3D/VolumeMesh3D.h"
#include "spdlog/spdlog.h"

#include <algorithm>
#include <array>
#include <iterator>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace Meshing
{

namespace
{

// The largest ring of tetrahedra around an edge that edge removal
// retriangulates. Every triangulation of the ring polygon is tried, 42 at 7.
constexpr std::size_t MAXIMUM_RING_SIZE = 7;

using Tetrahedron = std::array<NodeId, 4>;
using Slivers = std::vector<std::pair<double, std::size_t>>;
using Triangulation = std::vector<std::array<std::size_t, 3>>;

/// The edges and faces of the boundary triangles, which no swap may touch.
struct Boundary
{
    std::set<EdgeKey> edges;
    std::set<FaceKey> faces;
};

/// The bookkeeping of one pass: which tetrahedra each node belongs to (each list
/// sorted), the slots a swap rewrote in this pass (their slivers are skipped),
/// and the slots a swap left empty, dropped when the pass ends. Every accepted
/// swap keeps all three up to date.
struct PassBookkeeping
{
    std::vector<std::vector<std::size_t>> tetrahedraByNode;
    std::vector<bool> rewritten;
    std::vector<bool> emptied;
};

/// The slots of the tetrahedra a swap replaces, in ascending order, and the
/// tetrahedra that fill the same region. A 2-3 flip replaces two; the removal
/// of an edge replaces the ring around it.
struct Swap
{
    std::vector<std::size_t> replaced;
    std::vector<Tetrahedron> created;
};

struct SwapCounts
{
    std::map<std::size_t, std::size_t> edgeRemovalsByRingSize;
    std::size_t faceFlips = 0;
};

Boundary collectBoundary(const VolumeMesh3D& mesh);
PassBookkeeping indexTetrahedra(const VolumeMesh3D& mesh);
Slivers findSlivers(const VolumeMesh3D& mesh, double sliverAngleDegrees);
std::optional<Swap> bestSwap(std::size_t sliverIndex,
                             const Boundary& boundary,
                             const PassBookkeeping& bookkeeping,
                             const VolumeMesh3D& mesh);
void count(const Swap& swap, SwapCounts& counts);
void apply(const Swap& swap, PassBookkeeping& bookkeeping, VolumeMesh3D& mesh);
void dropEmptiedSlots(VolumeMesh3D& mesh, const std::vector<bool>& emptied);
void logSummary(const Slivers& initial, const Slivers& remaining, const SwapCounts& counts, double sliverAngleDegrees);

} // namespace

void SliverSwapper::swap(VolumeMesh3D& mesh, const SurfaceMesh3DQualitySettings& quality)
{
    auto sliverAngleDegrees = quality.sliverDihedralAngleDegrees;
    auto passes = quality.sliverSwapPasses;
    if (sliverAngleDegrees <= 0.0 || passes == 0) return;

    auto boundary = collectBoundary(mesh);
    auto initial = findSlivers(mesh, sliverAngleDegrees);
    SwapCounts counts;
    for (std::size_t pass = 0; pass < passes; ++pass)
    {
        auto bookkeeping = indexTetrahedra(mesh);
        bool changed = false;
        for (auto [angle, slot] : findSlivers(mesh, sliverAngleDegrees))
        {
            if (bookkeeping.rewritten[slot]) continue;
            auto best = bestSwap(slot, boundary, bookkeeping, mesh);
            if (!best) continue;
            count(*best, counts);
            apply(*best, bookkeeping, mesh);
            changed = true;
        }
        dropEmptiedSlots(mesh, bookkeeping.emptied);
        if (!changed) break;
    }
    logSummary(initial, findSlivers(mesh, sliverAngleDegrees), counts, sliverAngleDegrees);
}

namespace
{

Boundary collectBoundary(const VolumeMesh3D& mesh)
{
    Boundary boundary;
    for (auto& triangle : mesh.boundaryTriangles)
    {
        boundary.faces.insert(FaceKey(triangle));
        for (std::size_t corner = 0; corner < 3; ++corner)
            boundary.edges.insert(EdgeKey(triangle[corner], triangle[(corner + 1) % 3]));
    }
    return boundary;
}

PassBookkeeping indexTetrahedra(const VolumeMesh3D& mesh)
{
    PassBookkeeping bookkeeping{std::vector<std::vector<std::size_t>>(mesh.nodes.size()),
                                std::vector<bool>(mesh.tetrahedra.size(), false),
                                std::vector<bool>(mesh.tetrahedra.size(), false)};
    for (std::size_t index = 0; index < mesh.tetrahedra.size(); ++index)
        for (auto nodeId : mesh.tetrahedra[index])
            bookkeeping.tetrahedraByNode[nodeId.value()].push_back(index);
    return bookkeeping;
}

Slivers findSlivers(const VolumeMesh3D& mesh, double sliverAngleDegrees)
{
    return SliverFinder::find(mesh.tetrahedra, mesh.nodes, sliverAngleDegrees);
}

[[noreturn]] void throwBrokenMesh(const std::string& what)
{
    OPENLOOM_THROW_CODE(OpenLoom::MeshException, OpenLoom::MeshException::ErrorCode::INVALID_TOPOLOGY,
                        "SliverSwapper: " + what);
}

/// The slots of the tetrahedra that contain every one of nodeIds, ascending.
std::vector<std::size_t> tetrahedraContaining(const std::vector<NodeId>& nodeIds, const PassBookkeeping& bookkeeping)
{
    auto shared = bookkeeping.tetrahedraByNode[nodeIds.front().value()];
    for (std::size_t position = 1; position < nodeIds.size(); ++position)
    {
        auto& others = bookkeeping.tetrahedraByNode[nodeIds[position].value()];
        std::vector<std::size_t> both;
        std::set_intersection(shared.begin(), shared.end(), others.begin(), others.end(), std::back_inserter(both));
        shared = std::move(both);
    }
    return shared;
}

/// The tetrahedron's vertices with leading first and the rest in stored order,
/// the last two exchanged if needed so the order is an even permutation of
/// the stored one and so keeps its orientation.
Tetrahedron reorderedKeepingOrientation(const Tetrahedron& tetrahedron, const std::vector<NodeId>& leading)
{
    Tetrahedron reordered{};
    std::size_t filled = 0;
    for (auto nodeId : leading)
        reordered[filled++] = nodeId;
    for (auto nodeId : tetrahedron)
        if (std::find(leading.begin(), leading.end(), nodeId) == leading.end()) reordered[filled++] = nodeId;

    std::array<std::size_t, 4> storedPositions{};
    for (std::size_t corner = 0; corner < 4; ++corner)
        storedPositions[corner] = std::find(tetrahedron.begin(), tetrahedron.end(), reordered[corner]) - tetrahedron.begin();
    std::size_t inversions = 0;
    for (std::size_t first = 0; first < 4; ++first)
        for (std::size_t second = first + 1; second < 4; ++second)
            if (storedPositions[first] > storedPositions[second]) ++inversions;
    if (inversions % 2 == 1) std::swap(reordered[2], reordered[3]);
    return reordered;
}

/// The vertices around interior edge (node0, node1), in the order its ring of
/// tetrahedra links them: each tetrahedron (node0, node1, x, y), positively
/// ordered, links x to y. In a conforming mesh the ring of an edge on no
/// boundary triangle is one closed cycle; anything else throws.
std::vector<NodeId> ringPolygon(NodeId node0, NodeId node1, const std::vector<std::size_t>& ring, const VolumeMesh3D& mesh)
{
    std::map<NodeId, NodeId> next;
    for (auto slot : ring)
    {
        auto ordered = reorderedKeepingOrientation(mesh.tetrahedra[slot], {node0, node1});
        if (!next.emplace(ordered[2], ordered[3]).second) throwBrokenMesh("an interior edge's ring repeats a vertex");
    }
    std::vector<NodeId> polygon{next.begin()->first};
    std::set<NodeId> visited{polygon.front()};
    while (polygon.size() < ring.size())
    {
        auto link = next.find(polygon.back());
        if (link == next.end() || !visited.insert(link->second).second)
            throwBrokenMesh("an interior edge's ring is not one closed cycle");
        polygon.push_back(link->second);
    }
    auto closing = next.find(polygon.back());
    if (closing == next.end() || closing->second != polygon.front())
        throwBrokenMesh("an interior edge's ring is not one closed cycle");
    return polygon;
}

/// Every triangulation of the convex polygon first..last, each triangle's
/// corners in polygon order, in a fixed recursive order.
std::vector<Triangulation> allTriangulations(std::size_t first, std::size_t last)
{
    if (last - first < 2) return {Triangulation{}};
    std::vector<Triangulation> triangulations;
    for (auto apex = first + 1; apex < last; ++apex)
        for (auto& left : allTriangulations(first, apex))
            for (auto& right : allTriangulations(apex, last))
            {
                auto triangulation = left;
                triangulation.push_back({first, apex, last});
                triangulation.insert(triangulation.end(), right.begin(), right.end());
                triangulations.push_back(std::move(triangulation));
            }
    return triangulations;
}

const std::vector<Triangulation>& polygonTriangulations(std::size_t vertexCount)
{
    static auto table = []
    {
        std::array<std::vector<Triangulation>, MAXIMUM_RING_SIZE + 1> triangulations;
        for (std::size_t count = 3; count <= MAXIMUM_RING_SIZE; ++count)
            triangulations[count] = allTriangulations(0, count - 1);
        return triangulations;
    }();
    return table[vertexCount];
}

/// The removals of edge (node0, node1), one per triangulation of its ring
/// polygon. Polygon order is counterclockwise seen from node1, so a triangle
/// (vertex0, vertex1, vertex2) becomes (node0, vertex0, vertex1, vertex2) and
/// (node1, vertex0, vertex2, vertex1).
std::vector<Swap> edgeRemovals(NodeId node0,
                               NodeId node1,
                               const Boundary& boundary,
                               const PassBookkeeping& bookkeeping,
                               const VolumeMesh3D& mesh)
{
    std::vector<Swap> removals;
    if (boundary.edges.contains(EdgeKey(node0, node1))) return removals;
    auto ring = tetrahedraContaining({node0, node1}, bookkeeping);
    if (ring.size() > MAXIMUM_RING_SIZE) return removals;
    auto polygon = ringPolygon(node0, node1, ring, mesh);
    for (auto& triangulation : polygonTriangulations(polygon.size()))
    {
        Swap swap{ring, {}};
        for (auto& triangle : triangulation)
        {
            auto vertex0 = polygon[triangle[0]];
            auto vertex1 = polygon[triangle[1]];
            auto vertex2 = polygon[triangle[2]];
            swap.created.push_back({node0, vertex0, vertex1, vertex2});
            swap.created.push_back({node1, vertex0, vertex2, vertex1});
        }
        removals.push_back(std::move(swap));
    }
    return removals;
}

/// The 2-3 flip of the sliver's face opposite its corner apexCorner: the edge
/// between the two apexes replaces the face. Written as the sliver
/// (apex, x, y, z), positively ordered, the new tetrahedra are
/// (apex, otherApex, x, y), (apex, otherApex, y, z) and (apex, otherApex, z, x).
/// nullopt for a boundary face; an interior face that two tetrahedra do not
/// share throws.
std::optional<Swap> faceFlip(std::size_t sliverIndex,
                             std::size_t apexCorner,
                             const Boundary& boundary,
                             const PassBookkeeping& bookkeeping,
                             const VolumeMesh3D& mesh)
{
    auto& sliver = mesh.tetrahedra[sliverIndex];
    auto ordered = reorderedKeepingOrientation(sliver, {sliver[apexCorner]});
    if (boundary.faces.contains(FaceKey(ordered[1], ordered[2], ordered[3]))) return std::nullopt;
    auto sharing = tetrahedraContaining({ordered[1], ordered[2], ordered[3]}, bookkeeping);
    if (sharing.size() != 2) throwBrokenMesh("an interior face is not shared by exactly two tetrahedra");
    auto otherIndex = sharing[0] == sliverIndex ? sharing[1] : sharing[0];
    auto& other = mesh.tetrahedra[otherIndex];
    auto otherApex = *std::find_if(other.begin(), other.end(),
                                   [&](NodeId nodeId)
                                   { return std::find(ordered.begin() + 1, ordered.end(), nodeId) == ordered.end(); });
    auto apex = ordered[0];
    return Swap{sharing,
                {{apex, otherApex, ordered[1], ordered[2]},
                 {apex, otherApex, ordered[2], ordered[3]},
                 {apex, otherApex, ordered[3], ordered[1]}}};
}

/// The smallest dihedral angle of the swap's new tetrahedra; nullopt when one
/// of them is not positively oriented, exactly. Positive means
/// det[b - a, c - a, d - a] > 0, as in the extracted mesh; orientationSign()
/// takes its rows from the last point and so has the opposite sign.
std::optional<double> worstAngleIfValid(const Swap& swap, const VolumeMesh3D& mesh)
{
    auto worst = 180.0;
    for (auto& tetrahedron : swap.created)
    {
        std::array<Point3D, 4> points{mesh.nodes[tetrahedron[0].value()], mesh.nodes[tetrahedron[1].value()],
                                      mesh.nodes[tetrahedron[2].value()], mesh.nodes[tetrahedron[3].value()]};
        if (RobustPredicates3D::orientationSign(points[0], points[1], points[2], points[3]) >= 0) return std::nullopt;
        worst = std::min(worst, ElementGeometry3D::computeMinimumDihedralAngle(points));
    }
    return worst;
}

double worstReplacedAngle(const Swap& swap, const VolumeMesh3D& mesh)
{
    auto worst = 180.0;
    for (auto slot : swap.replaced)
        worst = std::min(worst, ElementGeometry3D::computeMinimumDihedralAngle(mesh.tetrahedra[slot], mesh.nodes));
    return worst;
}

/// The candidate whose new tetrahedra have the largest smallest angle, among
/// those that raise it above the replaced tetrahedra's; ties go to the first.
/// Candidates come from the sliver's six edges, then its four faces.
std::optional<Swap> bestSwap(std::size_t sliverIndex,
                             const Boundary& boundary,
                             const PassBookkeeping& bookkeeping,
                             const VolumeMesh3D& mesh)
{
    auto& sliver = mesh.tetrahedra[sliverIndex];
    std::vector<Swap> candidates;
    for (std::size_t corner0 = 0; corner0 < 4; ++corner0)
        for (auto corner1 = corner0 + 1; corner1 < 4; ++corner1)
            for (auto& removal : edgeRemovals(sliver[corner0], sliver[corner1], boundary, bookkeeping, mesh))
                candidates.push_back(std::move(removal));
    for (std::size_t apexCorner = 0; apexCorner < 4; ++apexCorner)
        if (auto flip = faceFlip(sliverIndex, apexCorner, boundary, bookkeeping, mesh)) candidates.push_back(std::move(*flip));

    std::optional<Swap> best;
    auto bestAngle = 0.0;
    for (auto& candidate : candidates)
    {
        auto angle = worstAngleIfValid(candidate, mesh);
        if (!angle || *angle <= worstReplacedAngle(candidate, mesh)) continue;
        if (best && *angle <= bestAngle) continue;
        bestAngle = *angle;
        best = std::move(candidate);
    }
    return best;
}

bool isFaceFlip(const Swap& swap)
{
    return swap.replaced.size() == 2;
}

void count(const Swap& swap, SwapCounts& counts)
{
    if (isFaceFlip(swap))
        ++counts.faceFlips;
    else
        ++counts.edgeRemovalsByRingSize[swap.replaced.size()];
}

void insertSorted(std::vector<std::size_t>& slots, std::size_t slot)
{
    slots.insert(std::lower_bound(slots.begin(), slots.end(), slot), slot);
}

/// Writes the new tetrahedra into the replaced slots in ascending order,
/// appends any beyond them and marks any left over as emptied.
void apply(const Swap& swap, PassBookkeeping& bookkeeping, VolumeMesh3D& mesh)
{
    for (auto slot : swap.replaced)
    {
        for (auto nodeId : mesh.tetrahedra[slot])
        {
            auto& slots = bookkeeping.tetrahedraByNode[nodeId.value()];
            slots.erase(std::lower_bound(slots.begin(), slots.end(), slot));
        }
        bookkeeping.rewritten[slot] = true;
    }
    for (std::size_t position = 0; position < swap.created.size(); ++position)
    {
        std::size_t slot;
        if (position < swap.replaced.size())
            slot = swap.replaced[position];
        else
        {
            slot = mesh.tetrahedra.size();
            mesh.tetrahedra.emplace_back();
            bookkeeping.rewritten.push_back(true);
            bookkeeping.emptied.push_back(false);
        }
        mesh.tetrahedra[slot] = swap.created[position];
        for (auto nodeId : swap.created[position])
            insertSorted(bookkeeping.tetrahedraByNode[nodeId.value()], slot);
    }
    for (auto position = swap.created.size(); position < swap.replaced.size(); ++position)
        bookkeeping.emptied[swap.replaced[position]] = true;
}

void dropEmptiedSlots(VolumeMesh3D& mesh, const std::vector<bool>& emptied)
{
    std::size_t kept = 0;
    for (std::size_t index = 0; index < mesh.tetrahedra.size(); ++index)
        if (!emptied[index]) mesh.tetrahedra[kept++] = mesh.tetrahedra[index];
    mesh.tetrahedra.resize(kept);
}

void logSummary(const Slivers& initial, const Slivers& remaining, const SwapCounts& counts, double sliverAngleDegrees)
{
    std::string edgeRemovals;
    for (auto& [ringSize, removals] : counts.edgeRemovalsByRingSize)
        edgeRemovals += fmt::format(" {}x{}", removals, ringSize);
    spdlog::info("SliverSwapper: slivers below {} degrees {} -> {}, worst {:.3f} -> {:.3f} degrees; "
                 "edge removals by ring size:{}; 2-3 flips: {}",
                 sliverAngleDegrees, initial.size(), remaining.size(),
                 initial.empty() ? sliverAngleDegrees : initial.front().first,
                 remaining.empty() ? sliverAngleDegrees : remaining.front().first,
                 edgeRemovals.empty() ? " none" : edgeRemovals, counts.faceFlips);
}

} // namespace

} // namespace Meshing
