#include "Meshing/Core/3D/RCDT/BoundaryDefectReporter.h"

#include "Common/Exceptions/GeometryException.h"
#include "Common/Exceptions/MeshException.h"
#include "Meshing/Core/3D/RCDT/RestrictedFaceAudit.h"
#include "Meshing/Data/3D/MeshData3D.h"
#include "Topology/Topology3D.h"

#include <spdlog/fmt/ranges.h>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <string>

namespace Meshing
{

namespace
{

BoundaryDefectKind3D toKind(RestrictedEdgeDefect defect);
Point3D nodeCoordinates(const MeshData3D& meshData, NodeId nodeId);
NodeId renumberNode(const std::vector<NodeId>& renumbering, NodeId nodeId);
std::string belowMinimumFeatureWidthSuffix(const BoundaryDefectReport3D& report);

} // namespace

std::vector<DefectiveRestrictedEdge> BoundaryDefectReporter::audit(const RestrictedFaceMap& restrictedFaces,
                                                                   const Topology3D::Topology3D& topology,
                                                                   const MeshData3D& meshData)
{
    auto edgeToAdjacentSurfaces = RestrictedFaceAudit::buildEdgeToAdjacentSurfaces(topology);
    auto& composites = topology.getCompositeSurfaceCollection();
    auto defects =
        RestrictedFaceAudit::findNonManifoldEdges(restrictedFaces, edgeToAdjacentSurfaces, composites, meshData);
    auto foldedEdges =
        RestrictedFaceAudit::findFoldedEdges(restrictedFaces, edgeToAdjacentSurfaces, composites, meshData);
    defects.insert(defects.end(), foldedEdges.begin(), foldedEdges.end());
    return defects;
}

BoundaryDefectReport3D BoundaryDefectReporter::toReport(const std::vector<DefectiveRestrictedEdge>& defects,
                                                        const MeshData3D& meshData,
                                                        const std::unordered_set<NodeId>& nodesBelowMinimumFeatureWidth,
                                                        const std::optional<std::vector<NodeId>>& renumbering)
{
    BoundaryDefectReport3D report;
    for (auto& defect : defects)
    {
        auto node0 = defect.edge.nodeIds[0];
        auto node1 = defect.edge.nodeIds[1];
        BoundaryDefect3D entry;
        entry.kind = toKind(defect.defect);
        entry.surfaceId = defect.surfaceId;
        entry.endpoints = {nodeCoordinates(meshData, node0), nodeCoordinates(meshData, node1)};
        entry.belowMinimumFeatureWidth =
            nodesBelowMinimumFeatureWidth.contains(node0) || nodesBelowMinimumFeatureWidth.contains(node1);
        if (renumbering)
            entry.nodeIds = std::array<NodeId, 2>{renumberNode(*renumbering, node0), renumberNode(*renumbering, node1)};
        report.defects.push_back(std::move(entry));
    }
    return report;
}

size_t BoundaryDefectReporter::count(const BoundaryDefectReport3D& report, BoundaryDefectKind3D kind)
{
    return static_cast<size_t>(std::count_if(report.defects.begin(), report.defects.end(),
                                             [kind](const BoundaryDefect3D& defect)
                                             { return defect.kind == kind; }));
}

void BoundaryDefectReporter::logSummary(const BoundaryDefectReport3D& report)
{
    if (!report.defects.empty())
    {
        spdlog::warn("RCDTMesher: boundary defects -- {} missing face, {} excess face, {} surface mismatch, {} folded{}",
                     count(report, BoundaryDefectKind3D::MissingFace),
                     count(report, BoundaryDefectKind3D::ExcessFace),
                     count(report, BoundaryDefectKind3D::SurfaceMismatch),
                     count(report, BoundaryDefectKind3D::FoldedFaces),
                     belowMinimumFeatureWidthSuffix(report));
    }
    if (!report.unmeshedSurfaceIds.empty())
    {
        spdlog::warn("RCDTMesher: surfaces without triangles in the mesh ({}): {}", report.unmeshedSurfaceIds.size(),
                     fmt::join(report.unmeshedSurfaceIds, ", "));
    }
}

namespace
{

BoundaryDefectKind3D toKind(RestrictedEdgeDefect defect)
{
    switch (defect)
    {
    case RestrictedEdgeDefect::MissingFace:
        return BoundaryDefectKind3D::MissingFace;
    case RestrictedEdgeDefect::ExcessFace:
        return BoundaryDefectKind3D::ExcessFace;
    case RestrictedEdgeDefect::SurfaceMismatch:
        return BoundaryDefectKind3D::SurfaceMismatch;
    case RestrictedEdgeDefect::FoldedFaces:
        return BoundaryDefectKind3D::FoldedFaces;
    }
    OPENLOOM_THROW_MESH(INVALID_OPERATION, "BoundaryDefectReporter: unknown RestrictedEdgeDefect");
}

Point3D nodeCoordinates(const MeshData3D& meshData, NodeId nodeId)
{
    auto node = meshData.getNode(nodeId);
    if (!node) OPENLOOM_THROW_ENTITY_NOT_FOUND("Node", std::to_string(nodeId.value()));
    return node->getCoordinates();
}

// ", N at features below the minimum feature width", or nothing when N is 0.
std::string belowMinimumFeatureWidthSuffix(const BoundaryDefectReport3D& report)
{
    auto flagged = std::ranges::count_if(report.defects, [](const BoundaryDefect3D& defect)
                                         { return defect.belowMinimumFeatureWidth; });
    if (flagged == 0) return {};
    return ", " + std::to_string(flagged) + " at features below the minimum feature width";
}

// Every defect edge belongs to a restricted face the output mesh carries as a
// triangle, so its nodes always survive the renumbering.
NodeId renumberNode(const std::vector<NodeId>& renumbering, NodeId nodeId)
{
    if (nodeId.value() >= renumbering.size() || renumbering[nodeId.value()] == NodeId::INVALID)
    {
        OPENLOOM_THROW_MESH(INVALID_OPERATION,
                            "BoundaryDefectReporter: defect node " + std::to_string(nodeId.value()) +
                                " is not in the output mesh");
    }
    return renumbering[nodeId.value()];
}

} // namespace

} // namespace Meshing
