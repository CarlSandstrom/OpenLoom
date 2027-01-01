#include "Topology/SlitTopologyBuilder.h"

#include "Common/DisjointSets.h"
#include "Topology/CompositeTopologyBuilder.h"

#include <algorithm>
#include <cstddef>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace Topology3D
{

namespace
{

using IdPairs = std::vector<std::array<std::string, 2>>;
using IdSet = std::unordered_set<std::string>;

/// The id that stands for each id after joining.
using RepresentativeIds = std::unordered_map<std::string, std::string>;

/// What closing the slits does to the ids of a topology.
struct Joining
{
    IdSet droppedSurfaceIds;
    RepresentativeIds edgeRepresentatives;
    RepresentativeIds cornerRepresentatives;
};

using Edges = std::unordered_map<std::string, Edge3D>;
using Corners = std::unordered_map<std::string, Corner3D>;
using Surfaces = std::unordered_map<std::string, Surface3D>;

IdPairs pairCoincidentCorners(const Topology3D& topology, const std::vector<Slit>& slits);
RepresentativeIds chooseRepresentatives(std::vector<std::string> ids, const IdPairs& joinedPairs);
Edges joinEdges(const Topology3D& topology, const Joining& joining);
Corners joinCorners(const Topology3D& topology, const Joining& joining, const Edges& joinedEdges);
Surfaces keepSurfaces(const Topology3D& topology,
                      const Joining& joining,
                      const Edges& joinedEdges,
                      const Corners& joinedCorners);
SeamCollection keepSeams(const SeamCollection& seams,
                         const RepresentativeIds& edgeRepresentatives,
                         const Edges& joinedEdges);

} // namespace

Topology3D SlitTopologyBuilder::build(const Topology3D& topology, const std::vector<Slit>& slits)
{
    Joining joining;
    IdPairs edgePairs;
    for (auto& slit : slits)
    {
        joining.droppedSurfaceIds.insert(slit.surfaceIds.begin(), slit.surfaceIds.end());
        for (auto& coincidentEdges : slit.coincidentEdges)
            edgePairs.push_back(coincidentEdges.edgeIds);
    }
    joining.edgeRepresentatives = chooseRepresentatives(topology.getAllEdgeIds(), edgePairs);
    joining.cornerRepresentatives = chooseRepresentatives(topology.getAllCornerIds(), pairCoincidentCorners(topology, slits));

    auto edges = joinEdges(topology, joining);
    auto corners = joinCorners(topology, joining, edges);
    Topology3D joined(keepSurfaces(topology, joining, edges, corners),
                      edges,
                      corners,
                      keepSeams(topology.getSeamCollection(), joining.edgeRepresentatives, edges),
                      topology.getCompositeSurfaceCollection());

    // A joined edge whose sides are all members of one composite lies inside it
    // now; building the same composites again drops it.
    std::vector<CompositeSurface> composites;
    for (auto& [compositeId, memberIds] : topology.getCompositeSurfaceCollection().getMembersByComposite())
        composites.push_back({compositeId, memberIds});
    return CompositeTopologyBuilder::build(joined, composites);
}

namespace
{

IdPairs pairCoincidentCorners(const Topology3D& topology, const std::vector<Slit>& slits)
{
    IdPairs pairs;
    for (auto& slit : slits)
    {
        for (auto& [edgeIds, isReversed] : slit.coincidentEdges)
        {
            auto& edge0 = topology.getEdge(edgeIds[0]);
            auto& edge1 = topology.getEdge(edgeIds[1]);
            auto& cornerIdAtStart = isReversed ? edge1.getEndCornerId() : edge1.getStartCornerId();
            auto& cornerIdAtEnd = isReversed ? edge1.getStartCornerId() : edge1.getEndCornerId();
            pairs.push_back({edge0.getStartCornerId(), cornerIdAtStart});
            pairs.push_back({edge0.getEndCornerId(), cornerIdAtEnd});
        }
    }
    return pairs;
}

RepresentativeIds chooseRepresentatives(std::vector<std::string> ids, const IdPairs& joinedPairs)
{
    std::ranges::sort(ids);
    std::unordered_map<std::string, std::size_t> indexById;
    for (std::size_t index = 0; index < ids.size(); ++index)
        indexById.emplace(ids[index], index);

    Common::DisjointSets groups(ids.size());
    for (auto& [id0, id1] : joinedPairs)
        groups.unite(indexById.at(id0), indexById.at(id1));

    // In sorted order, so the first id met of each group is its smallest.
    std::unordered_map<std::size_t, std::string> smallestIdByRoot;
    RepresentativeIds representatives;
    for (std::size_t index = 0; index < ids.size(); ++index)
        representatives.emplace(ids[index], smallestIdByRoot.emplace(groups.findRoot(index), ids[index]).first->second);
    return representatives;
}

/// A seam twin names corners that are not in the topology; they stand for
/// themselves.
const std::string& representativeCorner(const RepresentativeIds& cornerRepresentatives, const std::string& cornerId)
{
    auto found = cornerRepresentatives.find(cornerId);
    return found == cornerRepresentatives.end() ? cornerId : found->second;
}

Edges joinEdges(const Topology3D& topology, const Joining& joining)
{
    auto edgeIds = topology.getAllEdgeIds();
    std::ranges::sort(edgeIds);

    std::unordered_map<std::string, std::vector<std::string>> sidesByEdge;
    for (auto& edgeId : edgeIds)
    {
        auto& sides = sidesByEdge[joining.edgeRepresentatives.at(edgeId)];
        for (auto& surfaceId : topology.getEdge(edgeId).getAdjacentSurfaceIds())
        {
            if (!joining.droppedSurfaceIds.contains(surfaceId)) sides.push_back(surfaceId);
        }
    }

    Edges edges;
    for (auto& [edgeId, sides] : sidesByEdge)
    {
        auto& edge = topology.getEdge(edgeId);
        // Keep an edge that had no surface in the original topology.
        if (sides.empty() && !edge.getAdjacentSurfaceIds().empty()) continue;
        edges.emplace(edgeId, Edge3D(edgeId,
                                     representativeCorner(joining.cornerRepresentatives, edge.getStartCornerId()),
                                     representativeCorner(joining.cornerRepresentatives, edge.getEndCornerId()),
                                     sides));
    }
    return edges;
}

Corners joinCorners(const Topology3D& topology, const Joining& joining, const Edges& joinedEdges)
{
    std::unordered_map<std::string, std::set<std::string>> edgeIdsByCorner;
    std::unordered_map<std::string, std::set<std::string>> surfaceIdsByCorner;
    for (auto& [cornerId, representativeId] : joining.cornerRepresentatives)
    {
        auto& corner = topology.getCorner(cornerId);
        for (auto& edgeId : corner.getConnectedEdgeIds())
        {
            auto& joinedId = joining.edgeRepresentatives.at(edgeId);
            if (joinedEdges.contains(joinedId)) edgeIdsByCorner[representativeId].insert(joinedId);
        }
        for (auto& surfaceId : corner.getConnectedSurfaceIds())
        {
            if (!joining.droppedSurfaceIds.contains(surfaceId)) surfaceIdsByCorner[representativeId].insert(surfaceId);
        }
    }

    Corners corners;
    for (auto& [cornerId, representativeId] : joining.cornerRepresentatives)
    {
        if (cornerId != representativeId) continue;
        auto& edgeIds = edgeIdsByCorner[cornerId];
        // Keep a corner that had no edge in the original topology.
        if (edgeIds.empty() && !topology.getCorner(cornerId).getConnectedEdgeIds().empty()) continue;
        corners.emplace(cornerId, Corner3D(cornerId, edgeIds, surfaceIdsByCorner[cornerId]));
    }
    return corners;
}

/// The ids of the joined entities, each once, without the dropped ones.
template <typename Entity>
std::vector<std::string> mapToJoinedIds(const std::vector<std::string>& ids,
                                        const RepresentativeIds& representatives,
                                        const std::unordered_map<std::string, Entity>& joinedEntities)
{
    std::vector<std::string> result;
    for (auto& id : ids)
    {
        auto& joinedId = representatives.at(id);
        if (joinedEntities.contains(joinedId) && std::ranges::find(result, joinedId) == result.end())
            result.push_back(joinedId);
    }
    return result;
}

/// The remaining neighbours the surface had, then those across a joined edge.
std::vector<std::string> collectNeighbours(const Surface3D& surface,
                                           const std::vector<std::string>& edgeIds,
                                           const IdSet& droppedSurfaceIds,
                                           const Edges& joinedEdges)
{
    std::vector<std::string> surfaceIds;
    for (auto& surfaceId : surface.getAdjacentSurfaceIds())
    {
        if (!droppedSurfaceIds.contains(surfaceId)) surfaceIds.push_back(surfaceId);
    }
    for (auto& edgeId : edgeIds)
    {
        for (auto& surfaceId : joinedEdges.at(edgeId).getAdjacentSurfaceIds())
        {
            if (surfaceId != surface.getId() && std::ranges::find(surfaceIds, surfaceId) == surfaceIds.end())
                surfaceIds.push_back(surfaceId);
        }
    }
    return surfaceIds;
}

Surfaces keepSurfaces(const Topology3D& topology,
                      const Joining& joining,
                      const Edges& joinedEdges,
                      const Corners& joinedCorners)
{
    Surfaces surfaces;
    for (auto& surfaceId : topology.getAllSurfaceIds())
    {
        if (joining.droppedSurfaceIds.contains(surfaceId)) continue;
        auto& surface = topology.getSurface(surfaceId);

        std::vector<std::vector<std::string>> edgeLoops;
        for (auto& loop : surface.getEdgeLoops())
        {
            auto joinedLoop = mapToJoinedIds(loop, joining.edgeRepresentatives, joinedEdges);
            if (!joinedLoop.empty()) edgeLoops.push_back(std::move(joinedLoop));
        }

        auto edgeIds = mapToJoinedIds(surface.getBoundaryEdgeIds(), joining.edgeRepresentatives, joinedEdges);
        surfaces.emplace(surfaceId,
                         Surface3D(surfaceId,
                                   edgeIds,
                                   mapToJoinedIds(surface.getCornerIds(), joining.cornerRepresentatives, joinedCorners),
                                   collectNeighbours(surface, edgeIds, joining.droppedSurfaceIds, joinedEdges),
                                   edgeLoops));
    }
    return surfaces;
}

SeamCollection keepSeams(const SeamCollection& seams,
                         const RepresentativeIds& edgeRepresentatives,
                         const Edges& joinedEdges)
{
    SeamCollection kept;
    for (auto& twinId : seams.getSeamTwinEdgeIds())
    {
        auto& originalId = edgeRepresentatives.at(seams.getOriginalEdgeId(twinId));
        if (joinedEdges.contains(twinId) && joinedEdges.contains(originalId)) kept.addPair(originalId, twinId);
    }
    return kept;
}

} // namespace

} // namespace Topology3D
