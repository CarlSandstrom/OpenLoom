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

/// A neighbour of a narrow label whose wedge angle could be measured.
struct MeasuredNeighbour
{
    std::string labelId;
    double wedgeAngle;
    double lengthSharedByOnlyTwoSurfaces;
};

LabelIndex indexLabels(const Topology3D::Topology3D& topology);
std::vector<std::string> neighboursToJoin(const Geometry3D::GeometryCollection3D& geometry,
                                          const Topology3D::Topology3D& topology,
                                          const MembersByComposite& callerComposites,
                                          const NarrowSurface3D& narrow,
                                          double minimumFeatureWidth);
bool uniteUnlessTwoCallerComposites(Common::DisjointSets& groups,
                                    std::map<std::size_t, std::string>& callerCompositeByRoot,
                                    std::size_t index0,
                                    std::size_t index1);
std::vector<std::string> expandToSurfaces(const std::vector<std::string>& labelIds,
                                          const MembersByComposite& callerComposites);

} // namespace

NarrowSurfaceGrouping NarrowSurfaceGrouper::group(const Geometry3D::GeometryCollection3D& geometry,
                                                  const Topology3D::Topology3D& topology,
                                                  const std::vector<NarrowSurface3D>& narrowSurfaces,
                                                  double minimumFeatureWidth)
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
        for (auto& neighbourId :
             neighboursToJoin(geometry, topology, callerComposites, narrow, minimumFeatureWidth))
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

// An edge that bounds a third surface too does not count: a composite of the
// two neighbours would keep it, so it does not connect them.
double lengthSharedByOnlyTwoSurfaces(const Geometry3D::GeometryCollection3D& geometry,
                                     const Topology3D::Topology3D& topology,
                                     const std::vector<SharedEdge>& sharedEdges)
{
    double length = 0.0;
    for (auto& shared : sharedEdges)
    {
        if (topology.getEdge(shared.edgeId).getAdjacentSurfaceIds().size() > 2) continue;
        length += geometry.getEdge(shared.edgeId)->getLength();
    }
    return length;
}

// In id order, without the neighbours whose wedge angle cannot be measured.
std::vector<MeasuredNeighbour> measureNeighbours(const Geometry3D::GeometryCollection3D& geometry,
                                                 const Topology3D::Topology3D& topology,
                                                 const MembersByComposite& callerComposites,
                                                 const NarrowSurface3D& narrow)
{
    std::vector<MeasuredNeighbour> neighbours;
    auto memberIds = membersOf(narrow.surfaceId, callerComposites);
    for (auto& [neighbourId, sharedEdges] : sharedEdgesByNeighbour(topology, narrow.surfaceId, memberIds))
    {
        auto angle = smallestWedgeAngle(geometry, sharedEdges, PROBE_DISTANCE_PER_WIDTH * narrow.width);
        if (angle) neighbours.push_back({neighbourId, *angle, lengthSharedByOnlyTwoSurfaces(geometry, topology, sharedEdges)});
    }
    return neighbours;
}

// Every flat plain-surface neighbour, and the flattest flat caller composite.
std::vector<std::string> flatNeighbours(const std::vector<MeasuredNeighbour>& neighbours,
                                        const MembersByComposite& callerComposites)
{
    std::vector<std::string> neighbourIds;
    std::optional<MeasuredNeighbour> flattestComposite;
    for (auto& neighbour : neighbours)
    {
        if (neighbour.wedgeAngle < 180.0 - NarrowSurfaceGrouper::FLATNESS_TOLERANCE_DEGREES) continue;
        if (!callerComposites.contains(neighbour.labelId))
            neighbourIds.push_back(neighbour.labelId);
        else if (!flattestComposite || neighbour.wedgeAngle > flattestComposite->wedgeAngle)
            flattestComposite = neighbour;
    }

    if (flattestComposite) neighbourIds.push_back(flattestComposite->labelId);
    return neighbourIds;
}

// Ignores neighbours met at a sharp fold.
std::optional<std::string> flattestNeighbourAlongLongSides(const std::vector<MeasuredNeighbour>& neighbours,
                                                           double narrowWidth)
{
    std::optional<MeasuredNeighbour> flattest;
    for (auto& neighbour : neighbours)
    {
        if (neighbour.lengthSharedByOnlyTwoSurfaces < NarrowSurfaceGrouper::MINIMUM_SHARED_LENGTH_PER_WIDTH * narrowWidth) continue;
        if (neighbour.wedgeAngle < NarrowSurfaceGrouper::MINIMUM_MERGE_ANGLE_DEGREES) continue;
        if (!flattest || neighbour.wedgeAngle > flattest->wedgeAngle) flattest = neighbour;
    }
    if (!flattest) return std::nullopt;
    return flattest->labelId;
}

// None for a surface of no width, as where two of its curves touch: there is
// no room to probe into it.
std::vector<std::string> neighboursToJoin(const Geometry3D::GeometryCollection3D& geometry,
                                          const Topology3D::Topology3D& topology,
                                          const MembersByComposite& callerComposites,
                                          const NarrowSurface3D& narrow,
                                          double minimumFeatureWidth)
{
    if (narrow.width <= 0.0) return {};

    auto neighbours = measureNeighbours(geometry, topology, callerComposites, narrow);
    auto flatIds = flatNeighbours(neighbours, callerComposites);
    if (!flatIds.empty()) return flatIds;

    auto isNegligiblyNarrow = narrow.width <= NarrowSurfaceGrouper::NEGLIGIBLE_WIDTH_FRACTION * minimumFeatureWidth;
    if (!isNegligiblyNarrow) return {};

    auto flattestId = flattestNeighbourAlongLongSides(neighbours, narrow.width);
    if (!flattestId) return {};
    return {*flattestId};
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
