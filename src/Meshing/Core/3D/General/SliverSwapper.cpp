#include "Meshing/Core/3D/General/SliverSwapper.h"

#include "Common/Types.h"
#include "Meshing/Core/3D/General/ElementGeometry3D.h"
#include "Meshing/Core/3D/General/RobustPredicates3D.h"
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
using Edge = std::pair<NodeId, NodeId>;
using Face = std::array<NodeId, 3>;
using Triangulation = std::vector<std::array<std::size_t, 3>>;

/// The edges and faces of the boundary triangles, which no swap may touch.
struct Boundary
{
    std::set<Edge> edges;
    std::set<Face> faces;
};

/// The state of one pass: which tetrahedra each node belongs to (each list
/// sorted), the slots a swap rewrote in this pass (their slivers are skipped),
/// and the slots a swap left empty, dropped when the pass ends. Every accepted
/// swap keeps all three up to date.
struct Pass
{
    std::vector<std::vector<std::size_t>> tetrahedraByNode;
    std::vector<bool> rewritten;
    std::vector<bool> emptied;
};

/// The slots of the tetrahedra a swap replaces, in ascending order, and the
/// tetrahedra that fill the same region. Two replaced tetrahedra make a 2-3
/// flip; more make the removal of the edge they ring.
struct Swap
{
    std::vector<std::size_t> replaced;
    std::vector<Tetrahedron> created;
};

/// What the candidate swaps of one sliver are drawn from, and the list they
/// are collected in.
struct CandidateSearch
{
    const Boundary& boundary;
    const Pass& pass;
    const VolumeMesh3D& mesh;
    std::vector<Swap> candidates;
};

using SwapCounts = std::map<std::size_t, std::size_t>;

Boundary collectBoundary(const VolumeMesh3D& mesh);
Pass startPass(const VolumeMesh3D& mesh);
Slivers findSlivers(const VolumeMesh3D& mesh, double sliverAngleDegrees);
std::optional<Swap> bestSwap(std::size_t sliverIndex, const Boundary& boundary, const Pass& pass, const VolumeMesh3D& mesh);
void apply(const Swap& swap, Pass& pass, VolumeMesh3D& mesh);
void dropEmptiedSlots(VolumeMesh3D& mesh, const std::vector<bool>& emptied);
void logSummary(const Slivers& initial, const Slivers& remaining, const SwapCounts& counts, double sliverAngleDegrees);

} // namespace

void SliverSwapper::swap(VolumeMesh3D& mesh, const SurfaceMesh3DQualitySettings& quality)
{
    auto sliverAngleDegrees = quality.sliverDihedralAngleDegrees;
    auto passes = quality.sliverSwapPasses;
    if (!(sliverAngleDegrees > 0.0) || passes == 0) return;

    auto boundary = collectBoundary(mesh);
    auto initial = findSlivers(mesh, sliverAngleDegrees);
    SwapCounts swapsByReplacedCount;
    for (std::size_t passIndex = 0; passIndex < passes; ++passIndex)
    {
        auto pass = startPass(mesh);
        bool changed = false;
        for (auto& sliver : findSlivers(mesh, sliverAngleDegrees))
        {
            if (pass.rewritten[sliver.second]) continue;
            auto best = bestSwap(sliver.second, boundary, pass, mesh);
            if (!best) continue;
            ++swapsByReplacedCount[best->replaced.size()];
            apply(*best, pass, mesh);
            changed = true;
        }
        dropEmptiedSlots(mesh, pass.emptied);
        if (!changed) break;
    }
    logSummary(initial, findSlivers(mesh, sliverAngleDegrees), swapsByReplacedCount, sliverAngleDegrees);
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

/// The slots of the tetrahedra that contain every one of nodeIds, ascending.
std::vector<std::size_t> tetrahedraContaining(const std::vector<NodeId>& nodeIds, const Pass& pass)
{
    auto shared = pass.tetrahedraByNode[nodeIds.front().value()];
    for (std::size_t position = 1; position < nodeIds.size(); ++position)
    {
        auto& others = pass.tetrahedraByNode[nodeIds[position].value()];
        std::vector<std::size_t> both;
        std::set_intersection(shared.begin(), shared.end(), others.begin(), others.end(), std::back_inserter(both));
        shared = std::move(both);
    }
    return shared;
}

/// The tetrahedron's vertices with leading first and the rest in stored order,
/// the last two exchanged if needed so the order is an even permutation of
/// the stored one and so keeps its orientation.
Tetrahedron leadingWith(const Tetrahedron& tetrahedron, const std::vector<NodeId>& leading)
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

/// The vertices around edge (node0, node1), in the order its ring of
/// tetrahedra links them: each tetrahedron (node0, node1, x, y), positively
/// ordered, links x to y. nullopt when the ring is not one closed cycle.
std::optional<std::vector<NodeId>> ringPolygon(NodeId node0,
                                               NodeId node1,
                                               const std::vector<std::size_t>& ring,
                                               const VolumeMesh3D& mesh)
{
    std::map<NodeId, NodeId> next;
    for (auto slot : ring)
    {
        auto ordered = leadingWith(mesh.tetrahedra[slot], {node0, node1});
        if (!next.emplace(ordered[2], ordered[3]).second) return std::nullopt;
    }
    std::vector<NodeId> polygon{next.begin()->first};
    std::set<NodeId> visited{polygon.front()};
    while (polygon.size() < ring.size())
    {
        auto link = next.find(polygon.back());
        if (link == next.end() || !visited.insert(link->second).second) return std::nullopt;
        polygon.push_back(link->second);
    }
    auto closing = next.find(polygon.back());
    if (closing == next.end() || closing->second != polygon.front()) return std::nullopt;
    return polygon;
}

/// Every triangulation of the convex polygon first..last, each triangle's
/// corners in polygon order, in a fixed recursive order.
std::vector<Triangulation> triangulate(std::size_t first, std::size_t last)
{
    if (last - first < 2) return {Triangulation{}};
    std::vector<Triangulation> triangulations;
    for (auto apex = first + 1; apex < last; ++apex)
        for (auto& left : triangulate(first, apex))
            for (auto& right : triangulate(apex, last))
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
    static const auto table = []
    {
        std::array<std::vector<Triangulation>, MAXIMUM_RING_SIZE + 1> triangulations;
        for (std::size_t count = 3; count <= MAXIMUM_RING_SIZE; ++count)
            triangulations[count] = triangulate(0, count - 1);
        return triangulations;
    }();
    return table[vertexCount];
}

/// The removals of edge (node0, node1), one per triangulation of its ring
/// polygon. Polygon order is counterclockwise seen from node1, so a triangle
/// (vertex0, vertex1, vertex2) becomes (node0, vertex0, vertex1, vertex2) and
/// (node1, vertex0, vertex2, vertex1).
void appendEdgeRemovals(NodeId node0, NodeId node1, CandidateSearch& search)
{
    if (search.boundary.edges.contains(sortedEdge(node0, node1))) return;
    auto ring = tetrahedraContaining({node0, node1}, search.pass);
    if (ring.size() > MAXIMUM_RING_SIZE) return;
    auto polygon = ringPolygon(node0, node1, ring, search.mesh);
    if (!polygon) return;
    for (auto& triangulation : polygonTriangulations(polygon->size()))
    {
        Swap swap{ring, {}};
        for (auto& triangle : triangulation)
        {
            auto vertex0 = (*polygon)[triangle[0]];
            auto vertex1 = (*polygon)[triangle[1]];
            auto vertex2 = (*polygon)[triangle[2]];
            swap.created.push_back({node0, vertex0, vertex1, vertex2});
            swap.created.push_back({node1, vertex0, vertex2, vertex1});
        }
        search.candidates.push_back(std::move(swap));
    }
}

/// The 2-3 flip of the sliver's face opposite its corner apexCorner: the edge
/// between the two apexes replaces the face. Written as the sliver
/// (apex, x, y, z), positively ordered, the new tetrahedra are
/// (apex, otherApex, x, y), (apex, otherApex, y, z) and (apex, otherApex, z, x).
void appendFaceFlip(std::size_t sliverIndex, std::size_t apexCorner, CandidateSearch& search)
{
    auto& sliver = search.mesh.tetrahedra[sliverIndex];
    auto ordered = leadingWith(sliver, {sliver[apexCorner]});
    if (search.boundary.faces.contains(sortedFace({ordered[1], ordered[2], ordered[3]}))) return;
    auto sharing = tetrahedraContaining({ordered[1], ordered[2], ordered[3]}, search.pass);
    if (sharing.size() != 2) return;
    auto otherIndex = sharing[0] == sliverIndex ? sharing[1] : sharing[0];
    auto& other = search.mesh.tetrahedra[otherIndex];
    auto otherApex = *std::find_if(other.begin(), other.end(),
                                   [&](NodeId nodeId)
                                   { return std::find(ordered.begin() + 1, ordered.end(), nodeId) == ordered.end(); });
    auto apex = ordered[0];
    search.candidates.push_back(Swap{sharing,
                                     {{apex, otherApex, ordered[1], ordered[2]},
                                      {apex, otherApex, ordered[2], ordered[3]},
                                      {apex, otherApex, ordered[3], ordered[1]}}});
}

/// The smallest dihedral angle of the swap's new tetrahedra; nullopt when one
/// of them is not positively oriented, exactly. Positive means
/// det[b - a, c - a, d - a] > 0, as in the extracted mesh; orientationSign()
/// takes its rows from the last point and so has the opposite sign.
std::optional<double> worstCreatedAngle(const Swap& swap, const VolumeMesh3D& mesh)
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
std::optional<Swap> bestSwap(std::size_t sliverIndex, const Boundary& boundary, const Pass& pass, const VolumeMesh3D& mesh)
{
    auto& sliver = mesh.tetrahedra[sliverIndex];
    CandidateSearch search{boundary, pass, mesh, {}};
    for (std::size_t corner0 = 0; corner0 < 4; ++corner0)
        for (auto corner1 = corner0 + 1; corner1 < 4; ++corner1)
            appendEdgeRemovals(sliver[corner0], sliver[corner1], search);
    for (std::size_t apexCorner = 0; apexCorner < 4; ++apexCorner)
        appendFaceFlip(sliverIndex, apexCorner, search);

    std::optional<Swap> best;
    auto bestAngle = 0.0;
    for (auto& candidate : search.candidates)
    {
        auto angle = worstCreatedAngle(candidate, mesh);
        if (!angle || !(*angle > worstReplacedAngle(candidate, mesh))) continue;
        if (best && !(*angle > bestAngle)) continue;
        bestAngle = *angle;
        best = std::move(candidate);
    }
    return best;
}

void insertSorted(std::vector<std::size_t>& slots, std::size_t slot)
{
    slots.insert(std::lower_bound(slots.begin(), slots.end(), slot), slot);
}

/// Writes the new tetrahedra into the replaced slots in ascending order,
/// appends any beyond them and marks any left over as emptied.
void apply(const Swap& swap, Pass& pass, VolumeMesh3D& mesh)
{
    for (auto slot : swap.replaced)
    {
        for (auto nodeId : mesh.tetrahedra[slot])
        {
            auto& slots = pass.tetrahedraByNode[nodeId.value()];
            slots.erase(std::lower_bound(slots.begin(), slots.end(), slot));
        }
        pass.rewritten[slot] = true;
    }
    for (std::size_t position = 0; position < swap.created.size(); ++position)
    {
        auto slot = position < swap.replaced.size() ? swap.replaced[position] : mesh.tetrahedra.size();
        if (slot == mesh.tetrahedra.size())
        {
            mesh.tetrahedra.emplace_back();
            pass.rewritten.push_back(true);
            pass.emptied.push_back(false);
        }
        mesh.tetrahedra[slot] = swap.created[position];
        for (auto nodeId : swap.created[position])
            insertSorted(pass.tetrahedraByNode[nodeId.value()], slot);
    }
    for (auto position = swap.created.size(); position < swap.replaced.size(); ++position)
        pass.emptied[swap.replaced[position]] = true;
}

/// Keeps the order of the remaining tetrahedra.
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
    std::size_t faceFlips = 0;
    for (auto& [replacedCount, count] : counts)
    {
        if (replacedCount == 2)
            faceFlips = count;
        else
            edgeRemovals += fmt::format(" {}x{}", count, replacedCount);
    }
    spdlog::info("SliverSwapper: slivers below {} degrees {} -> {}, worst {:.3f} -> {:.3f} degrees; "
                 "edge removals by ring size:{}; 2-3 flips: {}",
                 sliverAngleDegrees, initial.size(), remaining.size(),
                 initial.empty() ? sliverAngleDegrees : initial.front().first,
                 remaining.empty() ? sliverAngleDegrees : remaining.front().first,
                 edgeRemovals.empty() ? " none" : edgeRemovals, faceFlips);
}

} // namespace

} // namespace Meshing
