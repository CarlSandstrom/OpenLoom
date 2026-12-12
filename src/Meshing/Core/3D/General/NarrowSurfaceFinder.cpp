#include "Meshing/Core/3D/General/NarrowSurfaceFinder.h"

#include "Common/Exceptions/MeshException.h"
#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Geometry/3D/Base/ICorner3D.h"
#include "Geometry/3D/Base/IEdge3D.h"
#include "Topology/CompositeSurfaceCollection.h"
#include "Topology/SeamCollection.h"
#include "Topology/Topology3D.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <queue>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace Meshing
{

namespace
{

// Samples per width along each curve: at two, a sample is never more than a
// quarter width from the nearest point of its curve.
constexpr double SAMPLES_PER_WIDTH = 2.0;

// Widths around a corner two curves share, or reach each other through short
// curves, within which they are not measured against each other; see the
// class comment for the 9.6 degrees it implies.
constexpr double CORNER_EXCLUSION_FACTOR = 6.0;

/// A boundary curve as a polyline of arc-length samples, with its corners.
/// The corner points come from the corners, not from the end samples: the
/// samples follow the curve's parameter, which may run from the topology's
/// end corner to its start.
struct SampledCurve
{
    std::array<Point3D, 2> cornerPoints;
    std::array<std::string, 2> cornerIds;
    double length;
    std::vector<Point3D> points;
};

/// Pairs of corners of one surface joined along its boundary by a path no
/// longer than the corner exclusion radius, each corner with itself included.
using CornerLinks = std::set<std::pair<std::string, std::string>>;

/// One polyline segment: points[index] to points[index + 1] of a curve.
struct SegmentReference
{
    std::size_t curveIndex;
    std::size_t index;
};

using CellKey = std::array<std::int64_t, 3>;
using SegmentGrid = std::map<CellKey, std::vector<SegmentReference>>;

std::map<std::string, SampledCurve> sampleCurves(const Geometry3D::GeometryCollection3D& geometry,
                                                 const Topology3D::Topology3D& topology,
                                                 double spacing);
std::map<std::string, std::set<std::string>> curvesBySurface(const Topology3D::Topology3D& topology,
                                                             const std::map<std::string, SampledCurve>& curves);
std::optional<NarrowSurface3D> measureSurface(const std::string& surfaceId,
                                              const std::vector<const SampledCurve*>& curves,
                                              double widthThreshold);

} // namespace

std::vector<NarrowSurface3D> NarrowSurfaceFinder::find(const Geometry3D::GeometryCollection3D& geometry,
                                                       const Topology3D::Topology3D& topology,
                                                       double widthThreshold)
{
    if (!(widthThreshold > 0.0) || !std::isfinite(widthThreshold))
        OPENLOOM_THROW_MESH(INVALID_OPERATION, "NarrowSurfaceFinder: the width must be finite and strictly positive");
    auto curves = sampleCurves(geometry, topology, widthThreshold / SAMPLES_PER_WIDTH);

    std::vector<NarrowSurface3D> narrowSurfaces;
    for (auto& [surfaceId, curveIds] : curvesBySurface(topology, curves))
    {
        std::vector<const SampledCurve*> surfaceCurves;
        for (auto& curveId : curveIds)
            surfaceCurves.push_back(&curves.at(curveId));
        if (auto narrowSurface = measureSurface(surfaceId, surfaceCurves, widthThreshold))
            narrowSurfaces.push_back(std::move(*narrowSurface));
    }
    return narrowSurfaces;
}

namespace
{

std::vector<Point3D> sampleByArcLength(const Geometry3D::IEdge3D& edge, double spacing)
{
    auto [firstParameter, lastParameter] = edge.getParameterBounds();
    auto segmentCount = std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(edge.getLength() / spacing)));

    std::vector<Point3D> points{edge.getPoint(firstParameter)};
    points.reserve(segmentCount + 1);
    auto parameter = firstParameter;
    for (std::size_t index = 1; index < segmentCount; ++index)
    {
        auto remainingSegments = static_cast<double>(segmentCount - index + 1);
        parameter = edge.getParameterAtArcLengthFraction(parameter, lastParameter, 1.0 / remainingSegments);
        points.push_back(edge.getPoint(parameter));
    }
    points.push_back(edge.getPoint(lastParameter));
    return points;
}

/// Every curve but the seam twins and degenerate edges, sampled once, by edge
/// id: a curve bounds two surfaces, and both measure it.
std::map<std::string, SampledCurve> sampleCurves(const Geometry3D::GeometryCollection3D& geometry,
                                                 const Topology3D::Topology3D& topology,
                                                 double spacing)
{
    std::map<std::string, SampledCurve> curves;
    for (auto& edgeId : topology.getAllEdgeIds())
    {
        if (topology.getSeamCollection().isSeamTwin(edgeId)) continue;
        auto edge = geometry.getEdge(edgeId);
        if (edge->isDegenerate()) continue;
        auto& topologyEdge = topology.getEdge(edgeId);
        std::array<std::string, 2> cornerIds{topologyEdge.getStartCornerId(), topologyEdge.getEndCornerId()};
        curves[edgeId] = {{geometry.getCorner(cornerIds[0])->getPoint(), geometry.getCorner(cornerIds[1])->getPoint()},
                          cornerIds,
                          edge->getLength(),
                          sampleByArcLength(*edge, spacing)};
    }
    return curves;
}

/// The boundary curves of each surface, by surface id or, for the members of
/// a composite, by composite id. Seam twins are replaced by their originals.
std::map<std::string, std::set<std::string>> curvesBySurface(const Topology3D::Topology3D& topology,
                                                             const std::map<std::string, SampledCurve>& curves)
{
    auto& seams = topology.getSeamCollection();
    auto& composites = topology.getCompositeSurfaceCollection();
    std::map<std::string, std::set<std::string>> result;
    for (auto& surfaceId : topology.getAllSurfaceIds())
    {
        auto& surfaceCurves = result[composites.getCompositeId(surfaceId)];
        for (auto& edgeId : topology.getSurface(surfaceId).getBoundaryEdgeIds())
        {
            auto& curveId = seams.isSeamTwin(edgeId) ? seams.getOriginalEdgeId(edgeId) : edgeId;
            if (curves.contains(curveId)) surfaceCurves.insert(curveId);
        }
    }
    return result;
}

CellKey cellOf(const Point3D& point, double cellSize)
{
    return {static_cast<std::int64_t>(std::floor(point.x() / cellSize)),
            static_cast<std::int64_t>(std::floor(point.y() / cellSize)),
            static_cast<std::int64_t>(std::floor(point.z() / cellSize))};
}

/// Each segment goes into every cell its bounding box overlaps.
SegmentGrid binSegments(const std::vector<const SampledCurve*>& curves, double cellSize)
{
    SegmentGrid grid;
    for (std::size_t curveIndex = 0; curveIndex < curves.size(); ++curveIndex)
    {
        auto& points = curves[curveIndex]->points;
        for (std::size_t index = 0; index + 1 < points.size(); ++index)
        {
            auto low = cellOf(points[index].cwiseMin(points[index + 1]), cellSize);
            auto high = cellOf(points[index].cwiseMax(points[index + 1]), cellSize);
            for (auto x = low[0]; x <= high[0]; ++x)
                for (auto y = low[1]; y <= high[1]; ++y)
                    for (auto z = low[2]; z <= high[2]; ++z)
                        grid[{x, y, z}].push_back({curveIndex, index});
        }
    }
    return grid;
}

Point3D closestPointOnSegment(const Point3D& point, const Point3D& start, const Point3D& end)
{
    Vector3D direction = end - start;
    auto lengthSquared = direction.squaredNorm();
    if (lengthSquared == 0.0) return start;
    auto fraction = std::clamp((point - start).dot(direction) / lengthSquared, 0.0, 1.0);
    return start + fraction * direction;
}

/// Every corner of the curves joined to every other along a path through the
/// curves no longer than maximumLength.
CornerLinks linkCorners(const std::vector<const SampledCurve*>& curves, double maximumLength)
{
    std::map<std::string, std::vector<std::pair<std::string, double>>> neighbours;
    for (auto curve : curves)
    {
        neighbours[curve->cornerIds[0]].emplace_back(curve->cornerIds[1], curve->length);
        neighbours[curve->cornerIds[1]].emplace_back(curve->cornerIds[0], curve->length);
    }

    CornerLinks links;
    using Reached = std::pair<double, std::string>;
    for (auto& [startId, unused] : neighbours)
    {
        std::priority_queue<Reached, std::vector<Reached>, std::greater<>> queue;
        queue.emplace(0.0, startId);
        while (!queue.empty())
        {
            auto [length, cornerId] = queue.top();
            queue.pop();
            if (!links.emplace(startId, cornerId).second) continue;
            for (auto& [neighbourId, curveLength] : neighbours.at(cornerId))
                if (length + curveLength <= maximumLength) queue.emplace(length + curveLength, neighbourId);
        }
    }
    return links;
}

/// True when point lies on curve within exclusionRadius of one of its
/// corners, and that corner is linked to a corner of other.
bool nearLinkedCorner(const Point3D& point,
                      const SampledCurve& curve,
                      const SampledCurve& other,
                      const CornerLinks& links,
                      double exclusionRadius)
{
    for (std::size_t end = 0; end < 2; ++end)
    {
        auto& cornerId = curve.cornerIds[end];
        auto linked = links.contains({cornerId, other.cornerIds[0]}) || links.contains({cornerId, other.cornerIds[1]});
        if (linked && (point - curve.cornerPoints[end]).norm() < exclusionRadius) return true;
    }
    return false;
}

/// The segments binned in point's cell and the 26 cells around it: every
/// segment closer to point than one cell size, and possibly others.
std::vector<SegmentReference> segmentsNear(const SegmentGrid& grid, const Point3D& point, double cellSize)
{
    std::vector<SegmentReference> segments;
    auto cell = cellOf(point, cellSize);
    for (auto x = cell[0] - 1; x <= cell[0] + 1; ++x)
        for (auto y = cell[1] - 1; y <= cell[1] + 1; ++y)
            for (auto z = cell[2] - 1; z <= cell[2] + 1; ++z)
            {
                auto binned = grid.find({x, y, z});
                if (binned != grid.end()) segments.insert(segments.end(), binned->second.begin(), binned->second.end());
            }
    return segments;
}

/// The closest pair of points on two different curves of one surface, if any
/// pair is closer than widthThreshold.
std::optional<NarrowSurface3D> measureSurface(const std::string& surfaceId,
                                              const std::vector<const SampledCurve*>& curves,
                                              double widthThreshold)
{
    auto cellSize = widthThreshold;
    auto grid = binSegments(curves, cellSize);
    auto exclusionRadius = CORNER_EXCLUSION_FACTOR * widthThreshold;
    auto links = linkCorners(curves, exclusionRadius);

    std::optional<NarrowSurface3D> narrowest;
    auto consider = [&](const Point3D& point, const SampledCurve& curve, const SegmentReference& segment)
    {
        auto& other = *curves[segment.curveIndex];
        if (&other == &curve || nearLinkedCorner(point, curve, other, links, exclusionRadius)) return;
        auto closest = closestPointOnSegment(point, other.points[segment.index], other.points[segment.index + 1]);
        auto distance = (closest - point).norm();
        if (distance < (narrowest ? narrowest->width : widthThreshold))
            narrowest = NarrowSurface3D{surfaceId, distance, {point, closest}};
    };

    for (auto curve : curves)
        for (auto& point : curve->points)
            for (auto& segment : segmentsNear(grid, point, cellSize))
                consider(point, *curve, segment);
    return narrowest;
}

} // namespace

} // namespace Meshing
