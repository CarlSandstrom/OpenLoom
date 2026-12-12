#include "Topology/CompositeTopologyBuilder.h"
#include "Common/Exceptions/TopologyException.h"
#include <algorithm>
#include <iterator>
#include <numeric>
#include <unordered_map>
#include <unordered_set>

namespace Topology3D
{

namespace
{

using IdSet = std::unordered_set<std::string>;

void validateGroups(const Topology3D& topology, const std::vector<CompositeSurface>& composites);
CompositeSurfaceCollection makeCollection(const std::vector<CompositeSurface>& composites);
void requireExistingCompositesWhole(const CompositeSurfaceCollection& existing,
                                    const CompositeSurfaceCollection& replacement);
IdSet findInternalEdges(const Topology3D& topology,
                        const std::vector<CompositeSurface>& composites,
                        const CompositeSurfaceCollection& collection);
void requireConnected(const CompositeSurface& composite, const Topology3D& topology, const IdSet& internalEdgeIds);
std::unordered_map<std::string, Corner3D> keptCorners(const Topology3D& topology,
                                                      const IdSet& droppedEdgeIds,
                                                      IdSet& droppedCornerIds);
std::unordered_map<std::string, Edge3D> keptEdges(const Topology3D& topology, const IdSet& droppedEdgeIds);
std::unordered_map<std::string, Surface3D> filteredSurfaces(const Topology3D& topology,
                                                            const IdSet& droppedEdgeIds,
                                                            const IdSet& droppedCornerIds);
SeamCollection keptSeams(const SeamCollection& seams, const IdSet& droppedEdgeIds);

} // namespace

Topology3D CompositeTopologyBuilder::build(const Topology3D& topology, const std::vector<CompositeSurface>& composites)
{
    validateGroups(topology, composites);
    auto collection = makeCollection(composites);
    requireExistingCompositesWhole(topology.getCompositeSurfaceCollection(), collection);

    auto droppedEdgeIds = findInternalEdges(topology, composites, collection);
    for (auto& composite : composites)
    {
        requireConnected(composite, topology, droppedEdgeIds);
    }

    IdSet droppedCornerIds;
    auto corners = keptCorners(topology, droppedEdgeIds, droppedCornerIds);

    return Topology3D(filteredSurfaces(topology, droppedEdgeIds, droppedCornerIds),
                      keptEdges(topology, droppedEdgeIds),
                      corners,
                      keptSeams(topology.getSeamCollection(), droppedEdgeIds),
                      std::move(collection));
}

namespace
{

void validateGroups(const Topology3D& topology, const std::vector<CompositeSurface>& composites)
{
    auto surfaceIdList = topology.getAllSurfaceIds();
    IdSet surfaceIds(surfaceIdList.begin(), surfaceIdList.end());
    IdSet compositeIds;
    IdSet groupedSurfaceIds;

    for (auto& composite : composites)
    {
        if (surfaceIds.contains(composite.id))
            OPENLOOM_THROW_TOPOLOGY(INCONSISTENT_TOPOLOGY,
                                    "Composite id '" + composite.id + "' is already a surface id");
        if (!compositeIds.insert(composite.id).second)
            OPENLOOM_THROW_TOPOLOGY(INCONSISTENT_TOPOLOGY,
                                    "Composite id '" + composite.id + "' is given twice");
        if (composite.surfaceIds.size() < 2)
            OPENLOOM_THROW_TOPOLOGY(INCONSISTENT_TOPOLOGY,
                                    "Composite '" + composite.id + "' needs at least two surfaces");

        for (auto& surfaceId : composite.surfaceIds)
        {
            if (!surfaceIds.contains(surfaceId))
                OPENLOOM_THROW_TOPOLOGY(ENTITY_NOT_FOUND,
                                        "Composite '" + composite.id + "' names unknown surface '" + surfaceId + "'");
            if (!groupedSurfaceIds.insert(surfaceId).second)
                OPENLOOM_THROW_TOPOLOGY(INCONSISTENT_TOPOLOGY,
                                        "Surface '" + surfaceId + "' is in more than one composite");
        }
    }
}

CompositeSurfaceCollection makeCollection(const std::vector<CompositeSurface>& composites)
{
    CompositeSurfaceCollection collection;
    for (auto& composite : composites)
    {
        collection.add(composite.id, composite.surfaceIds);
    }
    return collection;
}

// An existing composite has already lost its internal edges, so it cannot be
// split again: all its members must land in one replacement composite.
void requireExistingCompositesWhole(const CompositeSurfaceCollection& existing,
                                    const CompositeSurfaceCollection& replacement)
{
    for (auto& [compositeId, memberIds] : existing.getMembersByComposite())
    {
        auto& replacementId = replacement.getCompositeId(memberIds.front());
        bool whole = std::ranges::all_of(memberIds, [&](const std::string& surfaceId)
                                         { return replacement.getCompositeId(surfaceId) == replacementId; });
        if (!whole)
            OPENLOOM_THROW_TOPOLOGY(INCONSISTENT_TOPOLOGY,
                                    "Composite '" + compositeId + "' must lie whole inside one new composite");
    }
}

bool isInternal(const Edge3D& edge, const IdSet& compositeIds, const CompositeSurfaceCollection& collection)
{
    // One side only is an open edge: a border of the composite, never inside
    // it. A seam lists its surface once per side, so it has two.
    auto& adjacentSurfaceIds = edge.getAdjacentSurfaceIds();
    if (adjacentSurfaceIds.size() < 2)
        return false;

    auto& compositeId = collection.getCompositeId(adjacentSurfaceIds.front());
    if (!compositeIds.contains(compositeId))
        return false;

    return std::ranges::all_of(adjacentSurfaceIds, [&](const std::string& surfaceId)
                               { return collection.getCompositeId(surfaceId) == compositeId; });
}

IdSet findInternalEdges(const Topology3D& topology,
                        const std::vector<CompositeSurface>& composites,
                        const CompositeSurfaceCollection& collection)
{
    IdSet compositeIds;
    for (auto& composite : composites)
    {
        compositeIds.insert(composite.id);
    }

    IdSet internalEdgeIds;
    for (auto& edgeId : topology.getAllEdgeIds())
    {
        if (isInternal(topology.getEdge(edgeId), compositeIds, collection))
            internalEdgeIds.insert(edgeId);
    }
    return internalEdgeIds;
}

std::size_t findRoot(std::vector<std::size_t>& parents, std::size_t index)
{
    while (parents[index] != index)
    {
        parents[index] = parents[parents[index]];
        index = parents[index];
    }
    return index;
}

// The members of one existing composite count as connected: the edges that
// joined them were dropped when that composite was built.
void requireConnected(const CompositeSurface& composite, const Topology3D& topology, const IdSet& internalEdgeIds)
{
    std::unordered_map<std::string, std::size_t> memberIndices;
    for (std::size_t index = 0; index < composite.surfaceIds.size(); ++index)
    {
        memberIndices.emplace(composite.surfaceIds[index], index);
    }

    std::vector<std::size_t> parents(composite.surfaceIds.size());
    std::iota(parents.begin(), parents.end(), 0);
    std::size_t componentCount = parents.size();
    auto unite = [&](std::size_t first, std::size_t other)
    {
        auto firstRoot = findRoot(parents, first);
        auto otherRoot = findRoot(parents, other);
        if (firstRoot == otherRoot)
            return;
        parents[otherRoot] = firstRoot;
        --componentCount;
    };

    auto& existing = topology.getCompositeSurfaceCollection();
    std::unordered_map<std::string, std::size_t> firstMemberByExistingComposite;
    for (std::size_t index = 0; index < composite.surfaceIds.size(); ++index)
    {
        auto [first, inserted] =
            firstMemberByExistingComposite.emplace(existing.getCompositeId(composite.surfaceIds[index]), index);
        if (!inserted)
            unite(first->second, index);
    }

    for (auto& edgeId : internalEdgeIds)
    {
        auto& adjacentSurfaceIds = topology.getEdge(edgeId).getAdjacentSurfaceIds();
        auto first = memberIndices.find(adjacentSurfaceIds.front());
        if (first == memberIndices.end())
            continue;
        for (auto& surfaceId : adjacentSurfaceIds)
        {
            unite(first->second, memberIndices.at(surfaceId));
        }
    }

    if (componentCount != 1)
        OPENLOOM_THROW_TOPOLOGY(INVALID_CONNECTION,
                                "Surfaces of composite '" + composite.id + "' are not connected through shared edges");
}

std::vector<std::string> withoutIds(const std::vector<std::string>& ids, const IdSet& droppedIds)
{
    std::vector<std::string> kept;
    std::ranges::copy_if(ids, std::back_inserter(kept),
                         [&](const std::string& id)
                         { return !droppedIds.contains(id); });
    return kept;
}

std::set<std::string> withoutIds(const std::set<std::string>& ids, const IdSet& droppedIds)
{
    std::set<std::string> kept;
    std::ranges::copy_if(ids, std::inserter(kept, kept.end()),
                         [&](const std::string& id)
                         { return !droppedIds.contains(id); });
    return kept;
}

std::unordered_map<std::string, Edge3D> keptEdges(const Topology3D& topology, const IdSet& droppedEdgeIds)
{
    std::unordered_map<std::string, Edge3D> edges;
    for (auto& edgeId : topology.getAllEdgeIds())
    {
        if (!droppedEdgeIds.contains(edgeId))
            edges.emplace(edgeId, topology.getEdge(edgeId));
    }
    return edges;
}

// Fills droppedCornerIds as it goes: a corner is dropped when it has edges and
// every one of them is dropped.
std::unordered_map<std::string, Corner3D> keptCorners(const Topology3D& topology,
                                                      const IdSet& droppedEdgeIds,
                                                      IdSet& droppedCornerIds)
{
    std::unordered_map<std::string, Corner3D> corners;
    for (auto& cornerId : topology.getAllCornerIds())
    {
        auto& corner = topology.getCorner(cornerId);
        auto keptEdgeIds = withoutIds(corner.getConnectedEdgeIds(), droppedEdgeIds);
        if (keptEdgeIds.empty() && !corner.getConnectedEdgeIds().empty())
        {
            droppedCornerIds.insert(cornerId);
            continue;
        }
        corners.emplace(cornerId, Corner3D(cornerId, keptEdgeIds, corner.getConnectedSurfaceIds()));
    }
    return corners;
}

std::unordered_map<std::string, Surface3D> filteredSurfaces(const Topology3D& topology,
                                                            const IdSet& droppedEdgeIds,
                                                            const IdSet& droppedCornerIds)
{
    std::unordered_map<std::string, Surface3D> surfaces;
    for (auto& surfaceId : topology.getAllSurfaceIds())
    {
        auto& surface = topology.getSurface(surfaceId);

        std::vector<std::vector<std::string>> edgeLoops;
        for (auto& loop : surface.getEdgeLoops())
        {
            auto keptLoop = withoutIds(loop, droppedEdgeIds);
            if (!keptLoop.empty())
                edgeLoops.push_back(std::move(keptLoop));
        }

        surfaces.emplace(surfaceId,
                         Surface3D(surfaceId,
                                   withoutIds(surface.getBoundaryEdgeIds(), droppedEdgeIds),
                                   withoutIds(surface.getCornerIds(), droppedCornerIds),
                                   surface.getAdjacentSurfaceIds(),
                                   edgeLoops));
    }
    return surfaces;
}

// A seam pair is kept only when neither of its edges is dropped.
SeamCollection keptSeams(const SeamCollection& seams, const IdSet& droppedEdgeIds)
{
    SeamCollection kept;
    for (auto& twinId : seams.getSeamTwinEdgeIds())
    {
        auto& originalId = seams.getOriginalEdgeId(twinId);
        if (!droppedEdgeIds.contains(twinId) && !droppedEdgeIds.contains(originalId))
            kept.addPair(originalId, twinId);
    }
    return kept;
}

} // namespace

} // namespace Topology3D
