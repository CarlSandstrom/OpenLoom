#include "Meshing/Core/3D/RCDT/TetrahedronDelaunayRefiner.h"

#include "Meshing/Core/3D/General/ElementGeometry3D.h"
#include "Meshing/Core/3D/General/MeshingContext3D.h"
#include "Meshing/Core/3D/General/RegularConflictRegion.h"
#include "Meshing/Core/3D/RCDT/AmbientTetrahedronClassifier.h"
#include "Meshing/Data/3D/MeshData3D.h"
#include "Meshing/Data/3D/TetrahedronElement.h"
#include "spdlog/spdlog.h"

#include <algorithm>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

namespace Meshing
{

namespace
{

/// What a tetrahedron's criteria are measured from.
struct SquaredExtent
{
    double radius; // weighted circumradius
    double shortestEdge;
};

std::optional<SquaredExtent> squaredExtentOf(const TetrahedronElement& tetrahedron, const MeshData3D& meshData);

} // namespace

TetrahedronDelaunayRefiner::TetrahedronDelaunayRefiner(MeshingContext3D& context,
                                                       const Topology3D::Topology3D& topology,
                                                       const SurfaceMesh3DQualitySettings& settings,
                                                       double minimumEdgeLength) :
    context_(&context),
    surfaceRefiner_(context, topology, settings, minimumEdgeLength),
    ratioBound_(settings.tetrahedronCircumradiusToShortestEdgeRatio),
    radiusBound_(settings.maximumElementSize.value_or(std::numeric_limits<double>::infinity()) / 2.0)
{
}

void TetrahedronDelaunayRefiner::refine()
{
    surfaceRefiner_.refine();
    while (!surfaceRefiner_.hasReachedInsertionCap() && refineRound())
    {
    }
    if (surfaceRefiner_.hasReachedInsertionCap())
        spdlog::warn("TetrahedronDelaunayRefiner: reached the insertion cap");
    surfaceRefiner_.writeSnapshot("refined");
    spdlog::info("TetrahedronDelaunayRefiner: {} interior insertions, {} encroached facets refined instead, "
                 "{} tetrahedra left unrefined",
                 insertionCount_, encroachmentCount_, unrefinable_.size());
}

bool TetrahedronDelaunayRefiner::hasTooLargeElement() const
{
    if (surfaceRefiner_.hasTooLargeFacet()) return true;

    auto& meshData = context_->getMeshData();
    auto ambient = AmbientTetrahedronClassifier::classify(meshData, context_->getConnectivity(), surfaceRefiner_.getRestrictedFaces());
    for (auto& [elementId, element] : meshData.getElements())
    {
        auto tetrahedron = dynamic_cast<const TetrahedronElement*>(element.get());
        if (!tetrahedron || ambient.contains(elementId) || unrefinable_.contains(elementId)) continue;
        auto squaredExtent = squaredExtentOf(*tetrahedron, meshData);
        if (squaredExtent && squaredExtent->radius > radiusBound_ * radiusBound_) return true;
    }
    return false;
}

/// One pass over the bad tetrahedra inside the domain, as labelled at its
/// start: those failing the ratio, worst first, then those only too large,
/// largest first. Tetrahedra an earlier insertion in the pass
/// destroyed are skipped; their replacements are judged next pass.
bool TetrahedronDelaunayRefiner::refineRound()
{
    auto& meshData = context_->getMeshData();
    auto ambient = AmbientTetrahedronClassifier::classify(meshData, context_->getConnectivity(), surfaceRefiner_.getRestrictedFaces());

    double squaredRatioBound = ratioBound_ * ratioBound_;
    double squaredRadiusBound = radiusBound_ * radiusBound_;
    std::vector<std::pair<double, ElementId>> badTetrahedra;
    std::vector<std::pair<double, ElementId>> largeTetrahedra;
    for (auto& [elementId, element] : meshData.getElements())
    {
        auto tetrahedron = dynamic_cast<const TetrahedronElement*>(element.get());
        if (!tetrahedron || ambient.contains(elementId) || unrefinable_.contains(elementId))
            continue;
        auto squaredExtent = squaredExtentOf(*tetrahedron, meshData);
        if (!squaredExtent) continue;
        // CGAL's Cell_radius_edge_criterion.
        if (auto ratio = squaredExtent->radius / squaredExtent->shortestEdge; ratio > squaredRatioBound)
            badTetrahedra.emplace_back(ratio, elementId);
        else if (squaredExtent->radius > squaredRadiusBound)
            largeTetrahedra.emplace_back(squaredExtent->radius, elementId);
    }
    std::sort(badTetrahedra.begin(), badTetrahedra.end(), std::greater<>());
    std::sort(largeTetrahedra.begin(), largeTetrahedra.end(), std::greater<>());
    badTetrahedra.insert(badTetrahedra.end(), largeTetrahedra.begin(), largeTetrahedra.end());

    bool inserted = false;
    for (auto [badness, elementId] : badTetrahedra)
    {
        if (surfaceRefiner_.hasReachedInsertionCap())
            break;
        auto tetrahedron = dynamic_cast<const TetrahedronElement*>(meshData.getElement(elementId));
        if (tetrahedron && refineTetrahedron(elementId, *tetrahedron))
            inserted = true;
    }
    return inserted;
}

bool TetrahedronDelaunayRefiner::refineTetrahedron(ElementId elementId, const TetrahedronElement& tetrahedron)
{
    auto& meshData = context_->getMeshData();
    auto orthocenter = ElementGeometry3D(meshData).computeOrthocenter(tetrahedron);
    if (!orthocenter)
    {
        unrefinable_.insert(elementId);
        return false;
    }

    auto conflicting =
        RegularConflictRegion::find({elementId, ElementId::INVALID}, *orthocenter, meshData, context_->getConnectivity());
    if (conflicting.empty())
    {
        unrefinable_.insert(elementId);
        return false;
    }

    if (auto encroached = surfaceRefiner_.findEncroachedFacet(*orthocenter, conflicting))
    {
        if (!surfaceRefiner_.refineFacet(*encroached))
        {
            unrefinable_.insert(elementId);
            return false;
        }
        ++encroachmentCount_;
        surfaceRefiner_.refineQueued();
        return true;
    }

    if (RegularConflictRegion::isHiddenOrDuplicate(*orthocenter, conflicting, meshData))
    {
        unrefinable_.insert(elementId);
        return false;
    }

    surfaceRefiner_.insert(*orthocenter, std::move(conflicting), {});
    ++insertionCount_;
    surfaceRefiner_.refineQueued();
    return true;
}

namespace
{

/// nullopt for a tetrahedron without an orthocentre or with a non-positive
/// weighted radius, which no insertion inside it can improve.
std::optional<SquaredExtent> squaredExtentOf(const TetrahedronElement& tetrahedron, const MeshData3D& meshData)
{
    auto orthocenter = ElementGeometry3D(meshData).computeOrthocenter(tetrahedron);
    if (!orthocenter)
        return std::nullopt;
    auto& nodeIds = tetrahedron.getNodeIds();
    auto node0 = meshData.getNode(nodeIds[0]);
    double squaredRadius = (*orthocenter - node0->getCoordinates()).squaredNorm() - node0->getWeight();
    double squaredShortestEdge = std::numeric_limits<double>::max();
    for (std::size_t i = 0; i < 4; ++i)
        for (std::size_t j = i + 1; j < 4; ++j)
            squaredShortestEdge =
                std::min(squaredShortestEdge,
                         (meshData.getNode(nodeIds[i])->getCoordinates() - meshData.getNode(nodeIds[j])->getCoordinates())
                             .squaredNorm());
    if (squaredRadius <= 0.0 || squaredShortestEdge <= 0.0)
        return std::nullopt;
    return SquaredExtent{squaredRadius, squaredShortestEdge};
}

} // namespace

} // namespace Meshing
