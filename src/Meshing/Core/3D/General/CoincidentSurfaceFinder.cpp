#include "Meshing/Core/3D/General/CoincidentSurfaceFinder.h"

#include "Common/BoundingBox2D.h"
#include "Common/Types.h"
#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Geometry/3D/Base/ICorner3D.h"
#include "Geometry/3D/Base/IEdge3D.h"
#include "Geometry/3D/Base/ISurface3D.h"
#include "Meshing/Core/3D/General/BoundingBoxTree.h"
#include "Topology/Topology3D.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <optional>
#include <set>
#include <utility>

namespace Meshing
{

namespace
{

// Samples per parameter direction, tried in turn until enough fall inside the
// trimmed boundary.
constexpr std::array<int, 4> SAMPLE_GRID_SIZES{7, 13, 29, 61};
constexpr std::size_t MINIMUM_SAMPLES = 3;

// Where in its grid cell a sample sits. Off the round fractions, at which CAD
// models put their edges.
constexpr double SAMPLE_OFFSET = 0.37;

constexpr double MINIMUM_PARALLEL_COSINE = 0.999;

// A projection onto a spline is slow, so a surface is first covered with this
// many cells in each direction, and a sample far from all of them is not
// projected.
constexpr int COVER_CELLS = 16;

// The sag is measured at a few points only, so a cell reaches further than that.
constexpr double REACH_IN_SAGS = 4.0;
constexpr double REACH_IN_TOLERANCES = 10.0;

// Arc-length fractions at which two edges are compared.
constexpr std::array<double, 5> EDGE_FRACTIONS{0.0, 0.21, 0.5, 0.83, 1.0};

struct SurfaceSample
{
    Point3D point;
    Vector3D normal;
};

struct SampledSurface
{
    std::string id;
    const Geometry3D::ISurface3D* surface;
    std::vector<SurfaceSample> samples;
};

/// One parameter cell of a surface, as two triangles with the same box.
struct CoverCell
{
    std::size_t surfaceIndex;
    std::array<Eigen::Hyperplane<double, 3>, 2> planes;
    double reach;
};

struct SurfaceCover
{
    std::vector<CoverCell> cells;
    BoundingBoxTree tree; // over cells, each box widened by the cell's reach
};

/// For each surface with a sample on another, by the indices of the two: how
/// many of its samples lie there with opposite normals, which may be none.
using OppositeCounts = std::map<std::pair<std::size_t, std::size_t>, std::size_t>;

std::vector<SampledSurface> sampleSurfaces(const Geometry3D::GeometryCollection3D& geometry,
                                           const Topology3D::Topology3D& topology);
OppositeCounts findOverlaps(const std::vector<SampledSurface>& surfaces,
                            const Topology3D::CompositeSurfaceCollection& composites,
                            double tolerance);
std::optional<std::vector<Topology3D::CoincidentEdges>> matchBoundaries(
    const Geometry3D::GeometryCollection3D& geometry,
    const Topology3D::Topology3D& topology,
    const std::array<std::string, 2>& surfaceIds,
    double tolerance);

} // namespace

CoincidentSurfaces CoincidentSurfaceFinder::find(const Geometry3D::GeometryCollection3D& geometry,
                                                 const Topology3D::Topology3D& topology)
{
    auto tolerance = RELATIVE_TOLERANCE * geometry.getBoundingBox().diagonal().norm();
    auto surfaces = sampleSurfaces(geometry, topology);
    auto oppositeCounts = findOverlaps(surfaces, topology.getCompositeSurfaceCollection(), tolerance);

    std::set<std::pair<std::size_t, std::size_t>> coincidentPairs;
    for (auto& [indices, count] : oppositeCounts)
        coincidentPairs.insert(std::minmax(indices.first, indices.second));

    auto liesWhollyAgainst = [&](std::size_t index, std::size_t otherIndex)
    { return oppositeCounts[{index, otherIndex}] == surfaces[index].samples.size(); };

    CoincidentSurfaces result;
    std::set<std::string> slitSurfaceIds;
    for (auto [index0, index1] : coincidentPairs)
    {
        std::array<std::string, 2> pair{surfaces[index0].id, surfaces[index1].id};
        auto canBeInSlit = [&](const std::string& surfaceId)
        {
            return topology.getCompositeSurfaceCollection().getCompositeId(surfaceId) == surfaceId &&
                   !slitSurfaceIds.contains(surfaceId);
        };

        std::optional<std::vector<Topology3D::CoincidentEdges>> coincidentEdges;
        if (std::ranges::all_of(pair, canBeInSlit) && liesWhollyAgainst(index0, index1) &&
            liesWhollyAgainst(index1, index0))
        {
            coincidentEdges = matchBoundaries(geometry, topology, pair, tolerance);
        }

        if (!coincidentEdges)
        {
            result.otherPairs.push_back(pair);
            continue;
        }
        slitSurfaceIds.insert(pair.begin(), pair.end());
        result.slits.push_back({pair, std::move(*coincidentEdges)});
    }
    return result;
}

namespace
{

std::vector<SurfaceSample> sampleSurface(const Geometry3D::ISurface3D& surface)
{
    auto bounds = surface.getParameterBounds();
    std::vector<SurfaceSample> samples;
    for (auto gridSize : SAMPLE_GRID_SIZES)
    {
        samples.clear();
        for (int row = 0; row < gridSize; ++row)
        {
            for (int column = 0; column < gridSize; ++column)
            {
                auto u = std::lerp(bounds.getUMin(), bounds.getUMax(), (column + SAMPLE_OFFSET) / gridSize);
                auto v = std::lerp(bounds.getVMin(), bounds.getVMax(), (row + SAMPLE_OFFSET) / gridSize);
                if (!surface.isUVWithinTrimmedBoundary(u, v)) continue;
                if (auto normal = surface.getNormal(u, v)) samples.push_back({surface.getPoint(u, v), *normal});
            }
        }
        if (samples.size() >= MINIMUM_SAMPLES) break;
    }
    return samples;
}

/// Every surface, sorted by id, so that the result does not depend on hash order.
std::vector<SampledSurface> sampleSurfaces(const Geometry3D::GeometryCollection3D& geometry,
                                           const Topology3D::Topology3D& topology)
{
    auto surfaceIds = topology.getAllSurfaceIds();
    std::ranges::sort(surfaceIds);
    std::vector<SampledSurface> surfaces;
    for (auto& surfaceId : surfaceIds)
    {
        auto surface = geometry.getSurface(surfaceId);
        surfaces.push_back({surfaceId, surface, sampleSurface(*surface)});
    }
    return surfaces;
}

/// Adds the cells of one surface to cells, and their boxes to boxes.
void coverSurface(const Geometry3D::ISurface3D& surface,
                  std::size_t surfaceIndex,
                  double tolerance,
                  std::vector<CoverCell>& cells,
                  std::vector<Eigen::AlignedBox3d>& boxes)
{
    // Two intervals per cell: the cell corners, and the points between them that measure the sag.
    constexpr int INTERVALS = 2 * COVER_CELLS;
    auto bounds = surface.getParameterBounds();
    std::vector<Point3D> points;
    for (int row = 0; row <= INTERVALS; ++row)
    {
        for (int column = 0; column <= INTERVALS; ++column)
        {
            points.push_back(surface.getPoint(
                std::lerp(bounds.getUMin(), bounds.getUMax(), static_cast<double>(column) / INTERVALS),
                std::lerp(bounds.getVMin(), bounds.getVMax(), static_cast<double>(row) / INTERVALS)));
        }
    }

    for (int row = 0; row < INTERVALS; row += 2)
    {
        for (int column = 0; column < INTERVALS; column += 2)
        {
            auto pointAt = [&](int columnOffset, int rowOffset) -> const Point3D&
            { return points[(row + rowOffset) * (INTERVALS + 1) + column + columnOffset]; };
            auto& corner00 = pointAt(0, 0);
            auto& corner10 = pointAt(2, 0);
            auto& corner01 = pointAt(0, 2);
            auto& corner11 = pointAt(2, 2);

            auto sag = 0.0;
            auto includeSag = [&](const Point3D& between, const Point3D& end0, const Point3D& end1)
            { sag = std::max(sag, (between - 0.5 * (end0 + end1)).norm()); };
            includeSag(pointAt(1, 1), corner00, corner11); // the edge the two triangles share
            includeSag(pointAt(1, 0), corner00, corner10);
            includeSag(pointAt(1, 2), corner01, corner11);
            includeSag(pointAt(0, 1), corner00, corner01);
            includeSag(pointAt(2, 1), corner10, corner11);

            auto reach = REACH_IN_SAGS * sag + REACH_IN_TOLERANCES * tolerance;
            cells.push_back({surfaceIndex,
                             {Eigen::Hyperplane<double, 3>::Through(corner00, corner10, corner11),
                              Eigen::Hyperplane<double, 3>::Through(corner00, corner11, corner01)},
                             reach});

            Eigen::AlignedBox3d box;
            box.extend(corner00).extend(corner10).extend(corner01).extend(corner11);
            Point3D margin = Point3D::Constant(reach);
            boxes.emplace_back(box.min() - margin, box.max() + margin);
        }
    }
}

SurfaceCover coverSurfaces(const std::vector<SampledSurface>& surfaces, double tolerance)
{
    SurfaceCover cover;
    std::vector<Eigen::AlignedBox3d> boxes;
    for (std::size_t index = 0; index < surfaces.size(); ++index)
        coverSurface(*surfaces[index].surface, index, tolerance, cover.cells, boxes);
    cover.tree = BoundingBoxTree(boxes);
    return cover;
}

/// Every surface point may lie on, and possibly others: those with a cell
/// whose box holds the point and one of whose triangles has its plane within
/// reach.
std::set<std::size_t> surfacesNear(const SurfaceCover& cover, const Point3D& point)
{
    std::set<std::size_t> surfaceIndices;
    auto insideTheBox = 0.0;
    cover.tree.visitWithin(point, insideTheBox, [&](std::size_t cellIndex)
                           {
                               auto& cell = cover.cells[cellIndex];
                               if (std::ranges::any_of(cell.planes, [&](auto& plane)
                                                       { return plane.absDistance(point) <= cell.reach; }))
                                   surfaceIndices.insert(cell.surfaceIndex); });
    return surfaceIndices;
}

/// The cosine between the sample's normal and the surface's, when the sample
/// lies on the surface.
std::optional<double> normalCosineIfOn(const Geometry3D::ISurface3D& surface,
                                       const SurfaceSample& sample,
                                       double tolerance)
{
    auto parameters = surface.projectPointToUnderlyingSurface(sample.point);
    if (!parameters) return std::nullopt;
    auto u = parameters->x();
    auto v = parameters->y();
    if ((surface.getPoint(u, v) - sample.point).norm() > tolerance) return std::nullopt;
    if (!surface.isUVWithinTrimmedBoundary(u, v)) return std::nullopt;
    auto normal = surface.getNormal(u, v);
    if (!normal) return std::nullopt;
    auto cosine = normal->dot(sample.normal);
    if (std::abs(cosine) < MINIMUM_PARALLEL_COSINE) return std::nullopt;
    return cosine;
}

OppositeCounts findOverlaps(const std::vector<SampledSurface>& surfaces,
                            const Topology3D::CompositeSurfaceCollection& composites,
                            double tolerance)
{
    auto cover = coverSurfaces(surfaces, tolerance);
    OppositeCounts oppositeCounts;
    for (std::size_t index = 0; index < surfaces.size(); ++index)
    {
        auto& compositeId = composites.getCompositeId(surfaces[index].id);
        for (auto& sample : surfaces[index].samples)
        {
            for (auto otherIndex : surfacesNear(cover, sample.point))
            {
                auto& other = surfaces[otherIndex];
                if (composites.getCompositeId(other.id) == compositeId) continue;
                auto cosine = normalCosineIfOn(*other.surface, sample, tolerance);
                if (!cosine) continue;
                auto& oppositeCount = oppositeCounts[{index, otherIndex}];
                if (*cosine < 0.0) ++oppositeCount;
            }
        }
    }
    return oppositeCounts;
}

bool followSameCurve(const Geometry3D::IEdge3D& edge0, const Geometry3D::IEdge3D& edge1, double tolerance)
{
    auto pointAt = [](const Geometry3D::IEdge3D& edge, double fraction)
    {
        auto [start, end] = edge.getParameterBounds();
        return edge.getPoint(edge.getParameterAtArcLengthFraction(start, end, fraction));
    };
    auto agreeAt = [&](double fraction0, double fraction1)
    { return (pointAt(edge0, fraction0) - pointAt(edge1, fraction1)).norm() <= tolerance; };

    return std::ranges::all_of(EDGE_FRACTIONS, [&](double fraction)
                               { return agreeAt(fraction, fraction); }) ||
           std::ranges::all_of(EDGE_FRACTIONS, [&](double fraction)
                               { return agreeAt(fraction, 1.0 - fraction); });
}

/// Read off the corners rather than the curves: a curve's parameter may run
/// from the topology's end corner to its start.
bool runOppositeWays(const Geometry3D::GeometryCollection3D& geometry,
                     const Topology3D::Edge3D& edge0,
                     const Topology3D::Edge3D& edge1)
{
    auto distance = [&](const std::string& cornerId0, const std::string& cornerId1)
    { return (geometry.getCorner(cornerId0)->getPoint() - geometry.getCorner(cornerId1)->getPoint()).norm(); };
    return distance(edge0.getStartCornerId(), edge1.getEndCornerId()) +
               distance(edge0.getEndCornerId(), edge1.getStartCornerId()) <
           distance(edge0.getStartCornerId(), edge1.getStartCornerId()) +
               distance(edge0.getEndCornerId(), edge1.getEndCornerId());
}

/// The pairs of distinct edges along the same curve, when the boundaries of
/// the two surfaces match one to one and share an edge.
std::optional<std::vector<Topology3D::CoincidentEdges>> matchBoundaries(
    const Geometry3D::GeometryCollection3D& geometry,
    const Topology3D::Topology3D& topology,
    const std::array<std::string, 2>& surfaceIds,
    double tolerance)
{
    auto& edgeIds = topology.getSurface(surfaceIds[0]).getBoundaryEdgeIds();
    auto unmatchedIds = topology.getSurface(surfaceIds[1]).getBoundaryEdgeIds();
    if (edgeIds.size() != unmatchedIds.size()) return std::nullopt;

    auto canMatch = [&](const std::string& edgeId)
    { return !topology.getSeamCollection().isSeamTwin(edgeId) && !geometry.getEdge(edgeId)->isDegenerate(); };
    if (!std::ranges::all_of(edgeIds, canMatch) || !std::ranges::all_of(unmatchedIds, canMatch)) return std::nullopt;

    std::vector<Topology3D::CoincidentEdges> coincidentEdges;
    for (auto& edgeId : edgeIds)
    {
        auto match = std::ranges::find(unmatchedIds, edgeId);
        if (match == unmatchedIds.end())
        {
            match = std::ranges::find_if(unmatchedIds, [&](const std::string& otherId)
                                         { return followSameCurve(*geometry.getEdge(edgeId), *geometry.getEdge(otherId), tolerance); });
            if (match == unmatchedIds.end()) return std::nullopt;
            coincidentEdges.push_back({{edgeId, *match},
                                       runOppositeWays(geometry, topology.getEdge(edgeId), topology.getEdge(*match))});
        }
        unmatchedIds.erase(match);
    }
    if (coincidentEdges.size() == edgeIds.size()) return std::nullopt;
    return coincidentEdges;
}

} // namespace

} // namespace Meshing
