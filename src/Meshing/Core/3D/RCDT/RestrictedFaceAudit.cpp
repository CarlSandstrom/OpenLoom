#include "Meshing/Core/3D/RCDT/RestrictedFaceAudit.h"

#include "Common/Exceptions/MeshException.h"
#include "Meshing/Core/3D/General/ElementGeometry3D.h"
#include "Meshing/Data/3D/MeshData3D.h"
#include "Meshing/Data/CurveSegmentManager.h"
#include "Topology/CompositeSurfaceCollection.h"
#include "Topology/Topology3D.h"

#include <array>
#include <optional>
#include <set>
#include <string>
#include <utility>

namespace Meshing
{

namespace
{

/// Under this angle two faces on one edge are taken to lie on top of each
/// other. Legitimate CAD creases are far wider: the sharpest measured across
/// the golden models and the clip-4 part is 16 degrees.
constexpr double MAXIMUM_FOLD_ANGLE_DEGREES = 1.0;

/// One edge's restricted-face coverage set against what the CAD topology
/// calls for there -- the raw material of the invariant documented on
/// findNonManifoldEdges().
struct RestrictedEdgeCoverage
{
    std::unordered_map<std::string, size_t> actualBySurface;

    /// Which surfaces the edge's faces should belong to, and how many on
    /// each. Empty when the edge lies off any model curve AND its faces
    /// already disagree about the surface: 2 faces are still expected, but
    /// the faces themselves pin down no surface to expect them on.
    std::unordered_map<std::string, size_t> expectedBySurface;
};

using RestrictedEdgeCoverageMap = std::unordered_map<EdgeKey, RestrictedEdgeCoverage, EdgeKeyHash>;

/// A face on an edge: its third node and its surface, by composite id.
struct EdgeIncidentFace
{
    NodeId apex;
    std::string surfaceId;
};

std::array<EdgeKey, 3> faceEdges(const FaceKey& face);
std::optional<std::unordered_map<std::string, size_t>> expectedIncidentSurfaces(
    const EdgeKey& edge,
    const CurveSegmentManager& curveSegmentManager,
    const EdgeToAdjacentSurfacesMap& edgeToAdjacentSurfaces);
RestrictedEdgeCoverageMap buildEdgeCoverage(const RestrictedFaceMap& restrictedFaces,
                                            const EdgeToAdjacentSurfacesMap& edgeToAdjacentSurfaces,
                                            const Topology3D::CompositeSurfaceCollection& composites,
                                            const MeshData3D& meshData);
NodeId apexOf(const FaceKey& face, const EdgeKey& edge);
bool isCadWedge(const EdgeIncidentFace& face0,
                const EdgeIncidentFace& face1,
                const std::optional<std::unordered_map<std::string, size_t>>& curveSurfaces);
std::optional<std::string> findFirstFoldedPairSurface(
    const EdgeKey& edge,
    const std::vector<EdgeIncidentFace>& faces,
    const std::optional<std::unordered_map<std::string, size_t>>& curveSurfaces,
    const MeshData3D& meshData);

} // namespace

namespace RestrictedFaceAudit
{

EdgeToAdjacentSurfacesMap buildEdgeToAdjacentSurfaces(const Topology3D::Topology3D& topology)
{
    auto& composites = topology.getCompositeSurfaceCollection();
    EdgeToAdjacentSurfacesMap edgeToAdjacentSurfaces;
    for (const auto& edgeId : topology.getAllEdgeIds())
    {
        auto& adjacentSurfaceIds = edgeToAdjacentSurfaces[edgeId];
        for (const auto& surfaceId : topology.getEdge(edgeId).getAdjacentSurfaceIds())
            adjacentSurfaceIds.push_back(composites.getCompositeId(surfaceId));
    }
    return edgeToAdjacentSurfaces;
}

std::vector<DefectiveRestrictedEdge> findNonManifoldEdges(
    const RestrictedFaceMap& restrictedFaces,
    const EdgeToAdjacentSurfacesMap& edgeToAdjacentSurfaces,
    const Topology3D::CompositeSurfaceCollection& composites,
    const MeshData3D& meshData)
{
    std::vector<DefectiveRestrictedEdge> nonManifoldEdges;
    for (const auto& [edge, entry] : buildEdgeCoverage(restrictedFaces, edgeToAdjacentSurfaces, composites, meshData))
    {
        if (entry.expectedBySurface.empty())
        {
            nonManifoldEdges.push_back(
                {edge, entry.actualBySurface.begin()->first, RestrictedEdgeDefect::SurfaceMismatch});
            continue;
        }

        // A surface short of a face is reported in preference to one carrying
        // an excess: it names where a repair point has to be projected, while
        // an excess names only where one already is.
        std::optional<std::string> missingSurfaceId;
        std::optional<std::string> excessSurfaceId;
        for (const auto& [surfaceId, expectedCount] : entry.expectedBySurface)
        {
            auto actualIt = entry.actualBySurface.find(surfaceId);
            size_t actualCount = actualIt == entry.actualBySurface.end() ? 0 : actualIt->second;
            if (actualCount < expectedCount && !missingSurfaceId)
                missingSurfaceId = surfaceId;
            else if (actualCount > expectedCount && !excessSurfaceId)
                excessSurfaceId = surfaceId;
        }
        for (const auto& actualEntry : entry.actualBySurface)
        {
            // A surface not expected here at all: every face it contributes
            // is an excess one.
            if (!entry.expectedBySurface.count(actualEntry.first) && !excessSurfaceId)
                excessSurfaceId = actualEntry.first;
        }

        if (missingSurfaceId)
        {
            // Short on one surface and long on another is the expected number
            // of faces landing on the wrong surfaces, not a hole beside a
            // duplicate -- repair still projects onto the surface that is short.
            auto defect =
                excessSurfaceId ? RestrictedEdgeDefect::SurfaceMismatch : RestrictedEdgeDefect::MissingFace;
            nonManifoldEdges.push_back({edge, *missingSurfaceId, defect});
        }
        else if (excessSurfaceId)
        {
            nonManifoldEdges.push_back({edge, *excessSurfaceId, RestrictedEdgeDefect::ExcessFace});
        }
    }
    return nonManifoldEdges;
}

std::vector<DefectiveRestrictedEdge> findFoldedEdges(const RestrictedFaceMap& restrictedFaces,
                                                     const EdgeToAdjacentSurfacesMap& edgeToAdjacentSurfaces,
                                                     const Topology3D::CompositeSurfaceCollection& composites,
                                                     const MeshData3D& meshData)
{
    std::unordered_map<EdgeKey, std::vector<EdgeIncidentFace>, EdgeKeyHash> facesByEdge;
    for (const auto& [face, surfaceId] : restrictedFaces)
    {
        auto& compositeId = composites.getCompositeId(surfaceId);
        for (const auto& edge : faceEdges(face))
            facesByEdge[edge].push_back({apexOf(face, edge), compositeId});
    }

    auto& curveSegmentManager = meshData.getCurveSegmentManager();
    std::vector<DefectiveRestrictedEdge> foldedEdges;
    for (const auto& [edge, faces] : facesByEdge)
    {
        auto curveSurfaces = expectedIncidentSurfaces(edge, curveSegmentManager, edgeToAdjacentSurfaces);
        if (auto surfaceId = findFirstFoldedPairSurface(edge, faces, curveSurfaces, meshData))
            foldedEdges.push_back({edge, *surfaceId, RestrictedEdgeDefect::FoldedFaces});
    }
    return foldedEdges;
}

std::vector<std::string> findUnmeshedSurfaces(const RestrictedFaceMap& restrictedFaces,
                                              const Topology3D::Topology3D& topology)
{
    auto& composites = topology.getCompositeSurfaceCollection();
    std::set<std::string> unmeshedSurfaceIds;
    for (auto& surfaceId : topology.getAllSurfaceIds())
        unmeshedSurfaceIds.insert(composites.getCompositeId(surfaceId));
    for (auto& [face, surfaceId] : restrictedFaces)
        unmeshedSurfaceIds.erase(composites.getCompositeId(surfaceId));
    return {unmeshedSurfaceIds.begin(), unmeshedSurfaceIds.end()};
}

} // namespace RestrictedFaceAudit

namespace
{

std::array<EdgeKey, 3> faceEdges(const FaceKey& face)
{
    auto& nodeIds = face.nodeIds;
    return {EdgeKey(nodeIds[0], nodeIds[1]), EdgeKey(nodeIds[0], nodeIds[2]), EdgeKey(nodeIds[1], nodeIds[2])};
}

std::optional<std::unordered_map<std::string, size_t>> expectedIncidentSurfaces(
    const EdgeKey& edge,
    const CurveSegmentManager& curveSegmentManager,
    const EdgeToAdjacentSurfacesMap& edgeToAdjacentSurfaces)
{
    auto segmentId = curveSegmentManager.findSegmentId(edge.nodeIds[0], edge.nodeIds[1]);
    if (!segmentId)
        return std::nullopt;

    auto adjacentIt = edgeToAdjacentSurfaces.find(curveSegmentManager.getSegment(*segmentId).edgeId);
    if (adjacentIt == edgeToAdjacentSurfaces.end() || adjacentIt->second.empty())
        return std::nullopt;

    // A seam curve is listed twice against its own surface -- it bounds that
    // surface's UV domain on both sides -- which is exactly the expectation
    // of 2 same-surface faces it should carry, so the multiset is taken as
    // it comes rather than deduplicated.
    std::unordered_map<std::string, size_t> expected;
    for (const auto& surfaceId : adjacentIt->second)
        ++expected[surfaceId];
    return expected;
}

/// Every edge of the restricted-face set, with its coverage and the coverage
/// the CAD topology expects of it.
RestrictedEdgeCoverageMap buildEdgeCoverage(const RestrictedFaceMap& restrictedFaces,
                                            const EdgeToAdjacentSurfacesMap& edgeToAdjacentSurfaces,
                                            const Topology3D::CompositeSurfaceCollection& composites,
                                            const MeshData3D& meshData)
{
    RestrictedEdgeCoverageMap coverage;
    for (const auto& [face, surfaceId] : restrictedFaces)
    {
        auto& compositeId = composites.getCompositeId(surfaceId);
        for (const auto& edge : faceEdges(face))
        {
            ++coverage[edge].actualBySurface[compositeId];
        }
    }

    auto& curveSegmentManager = meshData.getCurveSegmentManager();
    for (auto& [edge, entry] : coverage)
    {
        if (auto fromTopology = expectedIncidentSurfaces(edge, curveSegmentManager, edgeToAdjacentSurfaces))
            entry.expectedBySurface = *fromTopology;
        else
        {
            // Off a model curve the topology fixes no expectation of its own,
            // so the surface-interior rule applies: 2 faces on one and the
            // same surface. WHICH surface is only pinned down when the faces
            // already agree -- when they don't, the count of 2 still stands
            // but there is no per-surface expectation left to check against.
            if (entry.actualBySurface.size() == 1)
                entry.expectedBySurface[entry.actualBySurface.begin()->first] = 2;
        }
    }
    return coverage;
}

NodeId apexOf(const FaceKey& face, const EdgeKey& edge)
{
    for (auto nodeId : face.nodeIds)
    {
        if (nodeId != edge.nodeIds[0] && nodeId != edge.nodeIds[1]) return nodeId;
    }
    OPENLOOM_THROW_MESH(INVALID_OPERATION, "RestrictedFaceAudit: face does not contain its edge");
}

/// Whether the two faces are on two different surfaces that both meet at the
/// curve the edge lies on: the CAD itself may close to a knife edge there, so
/// faces close together about the edge are not by themselves an overlap.
bool isCadWedge(const EdgeIncidentFace& face0,
                const EdgeIncidentFace& face1,
                const std::optional<std::unordered_map<std::string, size_t>>& curveSurfaces)
{
    return curveSurfaces && face0.surfaceId != face1.surfaceId && curveSurfaces->contains(face0.surfaceId) &&
           curveSurfaces->contains(face1.surfaceId);
}

/// Whether any two faces on the edge are folded onto each other, answered
/// with the surface of one face of the first such pair. curveSurfaces are the
/// surfaces meeting at the curve the edge lies on, nothing when it lies on
/// none.
std::optional<std::string> findFirstFoldedPairSurface(
    const EdgeKey& edge,
    const std::vector<EdgeIncidentFace>& faces,
    const std::optional<std::unordered_map<std::string, size_t>>& curveSurfaces,
    const MeshData3D& meshData)
{
    auto& edgeStart = meshData.getNode(edge.nodeIds[0])->getCoordinates();
    auto& edgeEnd = meshData.getNode(edge.nodeIds[1])->getCoordinates();
    for (size_t index0 = 0; index0 < faces.size(); ++index0)
    {
        auto& apex0 = meshData.getNode(faces[index0].apex)->getCoordinates();
        for (size_t index1 = index0 + 1; index1 < faces.size(); ++index1)
        {
            if (isCadWedge(faces[index0], faces[index1], curveSurfaces)) continue;
            auto& apex1 = meshData.getNode(faces[index1].apex)->getCoordinates();
            if (ElementGeometry3D::computeDihedralAngle(edgeStart, edgeEnd, apex0, apex1) < MAXIMUM_FOLD_ANGLE_DEGREES)
                return faces[index0].surfaceId;
        }
    }
    return std::nullopt;
}

} // namespace

} // namespace Meshing
