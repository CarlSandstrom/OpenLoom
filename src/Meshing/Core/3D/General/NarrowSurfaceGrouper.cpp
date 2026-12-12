#include "Meshing/Core/3D/General/NarrowSurfaceGrouper.h"

#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Meshing/Core/3D/General/EdgeWedgeAngle.h"
#include "Topology/CompositeSurfaceCollection.h"
#include "Topology/SeamCollection.h"
#include "Topology/Topology3D.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <iterator>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>

namespace Meshing
{

namespace
{

constexpr double FLATNESS_TOLERANCE_DEGREES = 10.0;
constexpr double STEP_PER_WIDTH = 0.25;

using MembersByComposite = std::map<std::string, std::vector<std::string>>;

/// A curve between a member of the narrow unit and a member of a neighbour.
struct SharedEdge
{
    std::string edgeId;
    std::string narrowSurfaceId;
    std::string neighbourSurfaceId;
};

std::vector<std::string> membersOf(const std::string& unitId, const MembersByComposite& callerComposites)
{
    auto composite = callerComposites.find(unitId);
    return composite == callerComposites.end() ? std::vector<std::string>{unitId} : composite->second;
}

std::map<std::string, std::vector<SharedEdge>> sharedEdgesByNeighbour(const Topology3D::Topology3D& topology,
                                                                      const std::string& unitId,
                                                                      const std::vector<std::string>& memberIds)
{
    auto& composites = topology.getCompositeSurfaceCollection();
    auto& seams = topology.getSeamCollection();

    std::map<std::string, std::vector<SharedEdge>> edgesByNeighbour;
    for (auto& memberId : memberIds)
    {
        for (auto& edgeId : topology.getSurface(memberId).getBoundaryEdgeIds())
        {
            if (seams.isSeamTwin(edgeId))
                continue;
            for (auto& neighbourId : topology.getEdge(edgeId).getAdjacentSurfaceIds())
            {
                auto& neighbourUnitId = composites.getCompositeId(neighbourId);
                if (neighbourUnitId != unitId)
                    edgesByNeighbour[neighbourUnitId].push_back({edgeId, memberId, neighbourId});
            }
        }
    }
    return edgesByNeighbour;
}

// The smallest wedge angle over the shared edges; nullopt when one cannot be
// measured.
std::optional<double> smallestWedgeAngle(const Geometry3D::GeometryCollection3D& geometry,
                                         const std::vector<SharedEdge>& sharedEdges,
                                         double stepLength)
{
    double smallest = 180.0;
    for (auto& shared : sharedEdges)
    {
        auto angle = EdgeWedgeAngle::measure(*geometry.getEdge(shared.edgeId),
                                             *geometry.getSurface(shared.narrowSurfaceId),
                                             *geometry.getSurface(shared.neighbourSurfaceId),
                                             stepLength);
        if (!angle)
            return std::nullopt;
        smallest = std::min(smallest, *angle);
    }
    return smallest;
}

// Every flat plain-surface neighbour, and the flattest flat caller composite.
std::vector<std::string> chooseNeighbours(const Geometry3D::GeometryCollection3D& geometry,
                                          const Topology3D::Topology3D& topology,
                                          const MembersByComposite& callerComposites,
                                          const NarrowSurface3D& narrow)
{
    std::vector<std::string> chosen;
    std::optional<std::pair<double, std::string>> flattestComposite;

    auto memberIds = membersOf(narrow.surfaceId, callerComposites);
    for (auto& [neighbourUnitId, sharedEdges] : sharedEdgesByNeighbour(topology, narrow.surfaceId, memberIds))
    {
        auto angle = smallestWedgeAngle(geometry, sharedEdges, STEP_PER_WIDTH * narrow.width);
        if (!angle || *angle < 180.0 - FLATNESS_TOLERANCE_DEGREES)
            continue;
        if (!callerComposites.contains(neighbourUnitId))
            chosen.push_back(neighbourUnitId);
        else if (!flattestComposite || *angle > flattestComposite->first)
            flattestComposite.emplace(*angle, neighbourUnitId);
    }

    if (flattestComposite)
        chosen.push_back(flattestComposite->second);
    return chosen;
}

/// Disjoint groups of units, each holding at most one caller composite.
class UnitGroups
{
public:
    explicit UnitGroups(const MembersByComposite& callerComposites)
    {
        for (auto& [compositeId, memberIds] : callerComposites)
        {
            callerCompositeByRoot_.emplace(compositeId, compositeId);
        }
    }

    const std::string& findRoot(const std::string& unitId)
    {
        auto entry = parents_.try_emplace(unitId, unitId).first;
        if (entry->second == unitId)
            return entry->first;
        auto& root = findRoot(entry->second);
        entry->second = root;
        return root;
    }

    std::optional<std::string> getCallerComposite(const std::string& unitId)
    {
        auto composite = callerCompositeByRoot_.find(findRoot(unitId));
        if (composite == callerCompositeByRoot_.end())
            return std::nullopt;
        return composite->second;
    }

    // Joins the groups of the two units; false, and nothing changes, when
    // both hold a caller composite.
    bool unite(const std::string& unitId, const std::string& otherUnitId)
    {
        auto root = findRoot(unitId);
        auto otherRoot = findRoot(otherUnitId);
        if (root == otherRoot)
            return true;

        auto composite = getCallerComposite(root);
        auto otherComposite = getCallerComposite(otherRoot);
        if (composite && otherComposite)
            return false;

        parents_[otherRoot] = root;
        if (otherComposite)
            callerCompositeByRoot_.emplace(root, *otherComposite);
        return true;
    }

    // The units seen so far, by the root of their group.
    std::map<std::string, std::vector<std::string>> getUnitsByRoot()
    {
        std::map<std::string, std::vector<std::string>> unitsByRoot;
        for (auto& [unitId, parent] : parents_)
        {
            unitsByRoot[findRoot(unitId)].push_back(unitId);
        }
        return unitsByRoot;
    }

private:
    std::map<std::string, std::string> parents_;
    std::map<std::string, std::string> callerCompositeByRoot_;
};

std::vector<std::string> expandToSurfaces(const std::vector<std::string>& unitIds,
                                          const MembersByComposite& callerComposites)
{
    std::vector<std::string> surfaceIds;
    for (auto& unitId : unitIds)
    {
        auto memberIds = membersOf(unitId, callerComposites);
        surfaceIds.insert(surfaceIds.end(), memberIds.begin(), memberIds.end());
    }
    std::ranges::sort(surfaceIds);
    return surfaceIds;
}

} // namespace

NarrowSurfaceGrouping NarrowSurfaceGrouper::group(const Geometry3D::GeometryCollection3D& geometry,
                                                  const Topology3D::Topology3D& topology,
                                                  const std::vector<NarrowSurface3D>& narrowSurfaces)
{
    auto callerComposites = topology.getCompositeSurfaceCollection().getMembersByComposite();

    auto narrowInIdOrder = narrowSurfaces;
    std::ranges::sort(narrowInIdOrder, {}, &NarrowSurface3D::surfaceId);

    UnitGroups groups(callerComposites);
    std::set<std::string> narrowIds;
    for (auto& narrow : narrowInIdOrder)
    {
        narrowIds.insert(narrow.surfaceId);
        groups.findRoot(narrow.surfaceId);
        for (auto& neighbourUnitId : chooseNeighbours(geometry, topology, callerComposites, narrow))
        {
            if (!groups.unite(narrow.surfaceId, neighbourUnitId))
                spdlog::warn("NarrowSurfaceGrouper: {} is not merged with {}: that would join caller composites {} "
                             "and {}",
                             narrow.surfaceId, neighbourUnitId, *groups.getCallerComposite(narrow.surfaceId),
                             *groups.getCallerComposite(neighbourUnitId));
        }
    }

    NarrowSurfaceGrouping grouping;
    std::set<std::string> mergedUnitIds;
    for (auto& [root, unitIds] : groups.getUnitsByRoot())
    {
        if (unitIds.size() < 2)
            continue;
        mergedUnitIds.insert(unitIds.begin(), unitIds.end());

        auto callerComposite = groups.getCallerComposite(root);
        auto smallestNarrowId = std::ranges::find_if(unitIds, [&](const std::string& unitId)
                                                     { return narrowIds.contains(unitId); });
        Topology3D::CompositeSurface composite{callerComposite ? *callerComposite : "auto_" + *smallestNarrowId,
                                               expandToSurfaces(unitIds, callerComposites)};
        grouping.composites.push_back(composite);
        grouping.automaticComposites.push_back(std::move(composite));
    }

    for (auto& [compositeId, memberIds] : callerComposites)
    {
        if (!mergedUnitIds.contains(compositeId))
            grouping.composites.push_back({compositeId, memberIds});
    }

    std::ranges::copy_if(narrowSurfaces, std::back_inserter(grouping.unmergedNarrowSurfaces),
                         [&](const NarrowSurface3D& narrow)
                         { return !mergedUnitIds.contains(narrow.surfaceId); });
    return grouping;
}

} // namespace Meshing
