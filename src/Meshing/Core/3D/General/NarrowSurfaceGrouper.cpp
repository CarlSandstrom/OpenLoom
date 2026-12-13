#include "Meshing/Core/3D/General/NarrowSurfaceGrouper.h"

#include "Common/DisjointSets.h"
#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Meshing/Core/3D/General/EdgeWedgeAngle.h"
#include "Topology/CompositeSurfaceCollection.h"
#include "Topology/SeamCollection.h"
#include "Topology/Topology3D.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <map>
#include <optional>
#include <ranges>
#include <set>
#include <string>
#include <utility>

namespace Meshing
{

namespace
{

constexpr double PROBE_DISTANCE_PER_WIDTH = 0.25;

using MembersByComposite = std::map<std::string, std::vector<std::string>>;

/// The topology's labels in id order, and each one's index in that order.
struct LabelIndex
{
    std::vector<std::string> labelIds;
    std::map<std::string, std::size_t> indexById;
};

/// A curve between a member of the narrow label and a member of a neighbour.
struct SharedEdge
{
    std::string edgeId;
    std::string narrowSurfaceId;
    std::string neighbourSurfaceId;
};

LabelIndex indexLabels(const Topology3D::Topology3D& topology);
std::vector<std::string> flatNeighboursToJoin(const Geometry3D::GeometryCollection3D& geometry,
                                              const Topology3D::Topology3D& topology,
                                              const MembersByComposite& callerComposites,
                                              const NarrowSurface3D& narrow);
bool uniteUnlessTwoCallerComposites(Common::DisjointSets& groups,
                                    std::map<std::size_t, std::string>& callerCompositeByRoot,
                                    std::size_t index0,
                                    std::size_t index1);
std::vector<std::string> expandToSurfaces(const std::vector<std::string>& labelIds,
                                          const MembersByComposite& callerComposites);

} // namespace

NarrowSurfaceGrouping NarrowSurfaceGrouper::group(const Geometry3D::GeometryCollection3D& geometry,
                                                  const Topology3D::Topology3D& topology,
                                                  const std::vector<NarrowSurface3D>& narrowSurfaces)
{
    auto callerComposites = topology.getCompositeSurfaceCollection().getMembersByComposite();
    auto labels = indexLabels(topology);

    Common::DisjointSets groups(labels.labelIds.size());
    std::map<std::size_t, std::string> callerCompositeByRoot;
    for (auto& compositeId : std::views::keys(callerComposites))
    {
        callerCompositeByRoot.emplace(labels.indexById.at(compositeId), compositeId);
    }

    auto narrowInIdOrder = narrowSurfaces;
    std::ranges::sort(narrowInIdOrder, {}, &NarrowSurface3D::surfaceId);
    for (auto& narrow : narrowInIdOrder)
    {
        auto narrowIndex = labels.indexById.at(narrow.surfaceId);
        for (auto& neighbourId : flatNeighboursToJoin(geometry, topology, callerComposites, narrow))
        {
            auto neighbourIndex = labels.indexById.at(neighbourId);
            if (uniteUnlessTwoCallerComposites(groups, callerCompositeByRoot, narrowIndex, neighbourIndex)) continue;
            spdlog::warn("NarrowSurfaceGrouper: {} is not merged with {}: that would join caller composites {} and {}",
                         narrow.surfaceId, neighbourId, callerCompositeByRoot.at(groups.findRoot(narrowIndex)),
                         callerCompositeByRoot.at(groups.findRoot(neighbourIndex)));
        }
    }

    std::map<std::size_t, std::vector<std::string>> labelIdsByRoot;
    for (std::size_t index = 0; index < labels.labelIds.size(); ++index)
    {
        labelIdsByRoot[groups.findRoot(index)].push_back(labels.labelIds[index]);
    }

    std::set<std::string> narrowIds;
    for (auto& narrow : narrowSurfaces)
    {
        narrowIds.insert(narrow.surfaceId);
    }

    NarrowSurfaceGrouping grouping;
    std::set<std::string> mergedLabelIds;
    for (auto& [root, labelIds] : labelIdsByRoot)
    {
        if (labelIds.size() < 2) continue;
        mergedLabelIds.insert(labelIds.begin(), labelIds.end());

        auto callerComposite = callerCompositeByRoot.find(root);
        auto compositeId =
            callerComposite != callerCompositeByRoot.end() ? callerComposite->second : "auto_" + std::ranges::min(labelIds | std::views::filter([&](const std::string& labelId)
                                                                                                                                                { return narrowIds.contains(labelId); }));
        grouping.composites.push_back({compositeId, expandToSurfaces(labelIds, callerComposites)});
        grouping.automaticCompositeIds.push_back(compositeId);
    }

    for (auto& [compositeId, memberIds] : callerComposites)
    {
        if (!mergedLabelIds.contains(compositeId)) grouping.composites.push_back({compositeId, memberIds});
    }

    std::ranges::copy_if(narrowSurfaces, std::back_inserter(grouping.unmergedNarrowSurfaces),
                         [&](const NarrowSurface3D& narrow)
                         { return !mergedLabelIds.contains(narrow.surfaceId); });
    return grouping;
}

namespace
{

LabelIndex indexLabels(const Topology3D::Topology3D& topology)
{
    auto& composites = topology.getCompositeSurfaceCollection();
    std::set<std::string> labelIds;
    for (auto& surfaceId : topology.getAllSurfaceIds())
    {
        labelIds.insert(composites.getCompositeId(surfaceId));
    }

    LabelIndex index{{labelIds.begin(), labelIds.end()}, {}};
    for (std::size_t position = 0; position < index.labelIds.size(); ++position)
    {
        index.indexById.emplace(index.labelIds[position], position);
    }
    return index;
}

std::vector<std::string> membersOf(const std::string& labelId, const MembersByComposite& callerComposites)
{
    auto composite = callerComposites.find(labelId);
    return composite == callerComposites.end() ? std::vector<std::string>{labelId} : composite->second;
}

std::map<std::string, std::vector<SharedEdge>> sharedEdgesByNeighbour(const Topology3D::Topology3D& topology,
                                                                      const std::string& labelId,
                                                                      const std::vector<std::string>& memberIds)
{
    auto& composites = topology.getCompositeSurfaceCollection();
    auto& seams = topology.getSeamCollection();

    std::map<std::string, std::vector<SharedEdge>> edgesByNeighbour;
    for (auto& memberId : memberIds)
    {
        for (auto& edgeId : topology.getSurface(memberId).getBoundaryEdgeIds())
        {
            if (seams.isSeamTwin(edgeId)) continue;
            for (auto& neighbourId : topology.getEdge(edgeId).getAdjacentSurfaceIds())
            {
                auto& neighbourLabelId = composites.getCompositeId(neighbourId);
                if (neighbourLabelId != labelId)
                    edgesByNeighbour[neighbourLabelId].push_back({edgeId, memberId, neighbourId});
            }
        }
    }
    return edgesByNeighbour;
}

// The smallest wedge angle over the shared edges; nullopt when one cannot be
// measured.
std::optional<double> smallestWedgeAngle(const Geometry3D::GeometryCollection3D& geometry,
                                         const std::vector<SharedEdge>& sharedEdges,
                                         double probeDistance)
{
    double smallest = 180.0;
    for (auto& shared : sharedEdges)
    {
        auto angle = EdgeWedgeAngle::measure(*geometry.getEdge(shared.edgeId),
                                             *geometry.getSurface(shared.narrowSurfaceId),
                                             *geometry.getSurface(shared.neighbourSurfaceId),
                                             probeDistance);
        if (!angle) return std::nullopt;
        smallest = std::min(smallest, *angle);
    }
    return smallest;
}

// Every flat plain-surface neighbour, and the flattest flat caller composite.
// None for a surface of no width, as where two of its curves touch: there is
// no room to probe into it.
std::vector<std::string> flatNeighboursToJoin(const Geometry3D::GeometryCollection3D& geometry,
                                              const Topology3D::Topology3D& topology,
                                              const MembersByComposite& callerComposites,
                                              const NarrowSurface3D& narrow)
{
    if (narrow.width <= 0.0) return {};

    std::vector<std::string> neighbourIds;
    std::optional<std::pair<double, std::string>> flattestComposite;

    auto memberIds = membersOf(narrow.surfaceId, callerComposites);
    for (auto& [neighbourId, sharedEdges] : sharedEdgesByNeighbour(topology, narrow.surfaceId, memberIds))
    {
        auto angle = smallestWedgeAngle(geometry, sharedEdges, PROBE_DISTANCE_PER_WIDTH * narrow.width);
        if (!angle || *angle < 180.0 - NarrowSurfaceGrouper::FLATNESS_TOLERANCE_DEGREES) continue;
        if (!callerComposites.contains(neighbourId))
            neighbourIds.push_back(neighbourId);
        else if (!flattestComposite || *angle > flattestComposite->first)
            flattestComposite.emplace(*angle, neighbourId);
    }

    if (flattestComposite) neighbourIds.push_back(flattestComposite->second);
    return neighbourIds;
}

// Joins the groups of the two labels; false, and nothing changes, when each
// group already holds a caller composite.
bool uniteUnlessTwoCallerComposites(Common::DisjointSets& groups,
                                    std::map<std::size_t, std::string>& callerCompositeByRoot,
                                    std::size_t index0,
                                    std::size_t index1)
{
    auto root0 = groups.findRoot(index0);
    auto root1 = groups.findRoot(index1);
    if (root0 == root1) return true;

    auto composite0 = callerCompositeByRoot.find(root0);
    auto composite1 = callerCompositeByRoot.find(root1);
    if (composite0 != callerCompositeByRoot.end() && composite1 != callerCompositeByRoot.end()) return false;

    std::optional<std::string> compositeId;
    for (auto composite : {composite0, composite1})
    {
        if (composite == callerCompositeByRoot.end()) continue;
        compositeId = composite->second;
        callerCompositeByRoot.erase(composite);
    }

    groups.unite(root0, root1);
    if (compositeId) callerCompositeByRoot.emplace(groups.findRoot(root0), *compositeId);
    return true;
}

std::vector<std::string> expandToSurfaces(const std::vector<std::string>& labelIds,
                                          const MembersByComposite& callerComposites)
{
    std::vector<std::string> surfaceIds;
    for (auto& labelId : labelIds)
    {
        auto memberIds = membersOf(labelId, callerComposites);
        surfaceIds.insert(surfaceIds.end(), memberIds.begin(), memberIds.end());
    }
    std::ranges::sort(surfaceIds);
    return surfaceIds;
}

} // namespace

} // namespace Meshing
