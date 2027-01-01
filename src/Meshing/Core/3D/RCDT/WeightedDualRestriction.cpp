#include "Meshing/Core/3D/RCDT/WeightedDualRestriction.h"

#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Geometry/3D/Base/ISurface3D.h"
#include "Meshing/Core/3D/General/ElementGeometry3D.h"
#include "Meshing/Core/3D/General/SurfaceProjector.h"
#include "Meshing/Data/3D/MeshData3D.h"
#include "Meshing/Data/3D/TetrahedronElement.h"
#include "Meshing/Data/Base/MeshConnectivity.h"
#include "Meshing/Data/Base/TriangleElement.h"
#include "Topology/Topology3D.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace Meshing
{

namespace
{

// Tessellation cell size over the minimum edge length. Measured (OPE-211): cells half this size run
// Blacktip_R24_CFD out of memory, and cells twice this size lose faces of the stepped cylinder with radii
// 10 and 10.02. TRIM_FOLLOWING_DEFLECTION_FACTOR in SurfaceTessellation.cpp was measured as a multiple of
// the minimum edge length too, so it has to change with this.
constexpr double TESSELLATION_CELL_SIZE_FACTOR = 2.0;

// Half-width, over the minimum edge length, of the bracket along the dual segment in which the exact
// crossing is sought around the tessellation's. Independent of the cell size: a bracket that grew with
// the cells reached the other of two close surfaces, and the same stepped cylinder lost faces.
constexpr double BRACKET_HALF_WIDTH_FACTOR = 1.0;

bool touchesBoundingTetrahedron(const FaceKey& face, const MeshData3D& meshData);
std::optional<Point3D> findCenterWithinTrim(const SurfaceTessellation::Crossing& tessellationCrossing,
                                            const Point3D& dualStart,
                                            const Point3D& dualEnd,
                                            double bracketHalfWidth,
                                            const Geometry3D::ISurface3D& surface);
std::optional<SurfaceProjector::SurfaceCrossing> refineAlongDualSegment(
    const SurfaceTessellation::Crossing& tessellationCrossing,
    const Point3D& dualStart,
    const Point3D& dualEnd,
    double bracketHalfWidth,
    const Geometry3D::ISurface3D& surface);

} // namespace

double weightedSquaredSurfaceBallRadius(const FaceKey& face, const RestrictedFacet& facet, const MeshData3D& meshData)
{
    auto vertex = meshData.getNode(face.nodeIds[0]);
    return (facet.surfaceCenter - vertex->getCoordinates()).squaredNorm() - vertex->getWeight();
}

WeightedDualRestriction::WeightedDualRestriction(const Geometry3D::GeometryCollection3D& geometry,
                                                 const Topology3D::Topology3D& topology,
                                                 double minimumEdgeLength) :
    geometry_(&geometry),
    bracketHalfWidth_(minimumEdgeLength * BRACKET_HALF_WIDTH_FACTOR)
{
    auto cellSize = minimumEdgeLength * TESSELLATION_CELL_SIZE_FACTOR;
    for (auto& surfaceId : topology.getAllSurfaceIds())
    {
        auto surface = geometry.getSurface(surfaceId);
        if (!surface) continue;
        surfaces_.push_back({surfaceId, {}});
        surfaces_.back().tessellation.build(*surface, cellSize);
    }

    std::vector<Eigen::AlignedBox3d> bounds;
    for (auto& surface : surfaces_)
        bounds.push_back(surface.tessellation.getBounds());
    surfaceTree_ = BoundingBoxTree(bounds);
}

std::optional<RestrictedFacet> WeightedDualRestriction::restrict(const FaceKey& face,
                                                                 const MeshData3D& meshData,
                                                                 const MeshConnectivity& connectivity) const
{
    if (touchesBoundingTetrahedron(face, meshData)) return std::nullopt;

    auto [elementId1, elementId2] = connectivity.getFaceElements(face);
    if (elementId1 == ElementId::INVALID || elementId2 == ElementId::INVALID) return std::nullopt;

    auto tetrahedron1 = dynamic_cast<const TetrahedronElement*>(meshData.getElement(elementId1));
    auto tetrahedron2 = dynamic_cast<const TetrahedronElement*>(meshData.getElement(elementId2));
    if (!tetrahedron1 || !tetrahedron2) return std::nullopt;

    auto dualStart = tetrahedronOrthocenters_.orthocenterOf(elementId1, *tetrahedron1, meshData);
    auto dualEnd = tetrahedronOrthocenters_.orthocenterOf(elementId2, *tetrahedron2, meshData);
    auto faceCenter = ElementGeometry3D(meshData).computeOrthocenter(TriangleElement(face.nodeIds));
    if (!dualStart || !dualEnd || !faceCenter) return std::nullopt;

    // Every crossing of every surface, tried nearest the face first. The first one
    // lying within its surface's trimmed patch wins. Trying only each surface's
    // nearest would let one just outside the trim hide a valid one behind it.
    struct CandidateCrossing
    {
        double squaredDistance;
        const std::string* surfaceId;
        SurfaceTessellation::Crossing crossing;
    };
    std::vector<CandidateCrossing> crossings;
    surfaceTree_.visitAlongSegment(*dualStart, *dualEnd, [&](std::size_t surfaceIndex)
                                   {
        auto& [surfaceId, tessellation] = surfaces_[surfaceIndex];
        for (auto& crossing : tessellation.findCrossings(*dualStart, *dualEnd, *faceCenter))
        {
            crossings.push_back({(crossing.point - *faceCenter).squaredNorm(), &surfaceId, crossing});
        } });
    // Stable and by surface id among equally near ones, so that the order does not
    // depend on the tree's.
    std::stable_sort(crossings.begin(), crossings.end(), [](const auto& left, const auto& right)
                     { return std::tie(left.squaredDistance, *left.surfaceId) <
                              std::tie(right.squaredDistance, *right.surfaceId); });

    for (auto& candidate : crossings)
    {
        auto& surface = *geometry_->getSurface(*candidate.surfaceId);
        auto center = findCenterWithinTrim(candidate.crossing, *dualStart, *dualEnd, bracketHalfWidth_, surface);
        if (center) return RestrictedFacet{*candidate.surfaceId, *center};
    }
    return std::nullopt;
}

namespace
{

bool touchesBoundingTetrahedron(const FaceKey& face, const MeshData3D& meshData)
{
    auto& boundingNodeIds = meshData.getBoundingNodeIds();
    if (!boundingNodeIds) return false;

    for (auto nodeId : face.nodeIds)
    {
        if (std::find(boundingNodeIds->begin(), boundingNodeIds->end(), nodeId) != boundingNodeIds->end()) return true;
    }
    return false;
}

// The exact crossing near the tessellation's, or the tessellation's own where there is none; nullopt when
// that is off the face. The tessellation extends up to two cells past the trim boundary and the exact
// crossing is solved on the untrimmed surface, so a crossing can land on the surface but off the face
// (SharpCreaseBracket, where two flange planes extended past their faces intersect).
std::optional<Point3D> findCenterWithinTrim(const SurfaceTessellation::Crossing& tessellationCrossing,
                                            const Point3D& dualStart,
                                            const Point3D& dualEnd,
                                            double bracketHalfWidth,
                                            const Geometry3D::ISurface3D& surface)
{
    auto exactCrossing = refineAlongDualSegment(tessellationCrossing, dualStart, dualEnd, bracketHalfWidth, surface);
    if (exactCrossing)
    {
        // Not projected to get its parameters: that is slow on spline surfaces, and stops at the end of the
        // surface's range, so it accepts a point just outside the face (OPE-312).
        if (!surface.isUVWithinTrimmedBoundary(exactCrossing->uv.x(), exactCrossing->uv.y())) return std::nullopt;
        return exactCrossing->point;
    }

    // The tessellation's crossing lies off the surface and its uv is only interpolated, so project the point
    // to get the parameters for the trim check.
    auto uv = surface.projectPointToUnderlyingSurface(tessellationCrossing.point);
    if (!uv || !surface.isUVWithinTrimmedBoundary(uv->x(), uv->y())) return std::nullopt;
    return tessellationCrossing.point;
}

// The exact crossing of the dual segment with the surface, sought in a bracket around the tessellation's
// crossing and seeded from its parameters. The centre must stay on the dual line: projecting onto the
// surface instead moved it sideways into a protecting ball (HexNutChamfered, 0.035 off the line).
// Nullopt when there is no exact crossing within the bracket.
std::optional<SurfaceProjector::SurfaceCrossing> refineAlongDualSegment(
    const SurfaceTessellation::Crossing& tessellationCrossing,
    const Point3D& dualStart,
    const Point3D& dualEnd,
    double bracketHalfWidth,
    const Geometry3D::ISurface3D& surface)
{
    Point3D direction = dualEnd - dualStart;
    double squaredLength = direction.squaredNorm();
    if (squaredLength <= 0.0) return std::nullopt;

    double hit = (tessellationCrossing.point - dualStart).dot(direction) / squaredLength;
    double halfWidthFraction = bracketHalfWidth / std::sqrt(squaredLength);
    Point3D bracketStart = dualStart + std::max(0.0, hit - halfWidthFraction) * direction;
    Point3D bracketEnd = dualStart + std::min(1.0, hit + halfWidthFraction) * direction;
    return SurfaceProjector::findSurfaceCrossing(bracketStart, bracketEnd, surface, tessellationCrossing.uv);
}

} // namespace

} // namespace Meshing
