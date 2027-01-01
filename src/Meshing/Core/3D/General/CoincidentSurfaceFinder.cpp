#include "Meshing/Core/3D/General/CoincidentSurfaceFinder.h"

#include "Common/BoundingBox2D.h"
#include "Common/Types.h"
#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Geometry/3D/Base/ICorner3D.h"
#include "Geometry/3D/Base/IEdge3D.h"
#include "Geometry/3D/Base/ISurface3D.h"
#include "Meshing/Core/3D/General/NearbySurfaceIndex.h"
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

// How far apart two points may be and still count as the same, as a fraction of
// the model's bounding-box diagonal.
constexpr double RELATIVE_TOLERANCE = 1e-6;

// Samples per parameter direction, tried in turn until enough fall inside the
// trimmed boundary.
constexpr std::array<int, 4> SAMPLE_GRID_SIZES{7, 13, 29, 61};
// Three, so that a surface is judged by a single spot only when the finest grid
// finds no more.
constexpr std::size_t MINIMUM_SAMPLES = 3;

// Where in its grid cell a sample sits. Off the round fractions, at which CAD
// models put their edges.
constexpr double SAMPLE_OFFSET = 0.37;

// Normals within 2.6 degrees count as parallel. The tolerance already decides
// whether two surfaces touch; this only leaves out surfaces that cross.
constexpr double MINIMUM_PARALLEL_COSINE = 0.999;

// How much of one of two surfaces must lie on the other when they share a
// boundary edge. Neighbours that meet almost smoothly touch next to that edge.
constexpr double MINIMUM_NEIGHBOUR_OVERLAP = 0.5;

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

/// How many samples of one surface lie on another.
struct Overlap
{
    std::size_t sampleCount = 0;
    std::size_t oppositeNormalCount = 0; // of those, where the two face opposite ways
};

/// By the index of the sampled surface, then of the other. Surfaces that do
/// not overlap have no entry.
using Overlaps = std::map<std::pair<std::size_t, std::size_t>, Overlap>;

std::vector<SampledSurface> sampleSurfaces(const Geometry3D::GeometryCollection3D& geometry,
                                           const Topology3D::Topology3D& topology);
Overlaps findOverlaps(const std::vector<SampledSurface>& surfaces,
                      const Topology3D::CompositeSurfaceCollection& composites,
                      double tolerance);
bool shareBoundaryEdge(const Topology3D::Surface3D& surface0, const Topology3D::Surface3D& surface1);
std::optional<std::vector<Topology3D::CoincidentEdges>> matchSlitBoundaries(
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
    auto overlaps = findOverlaps(surfaces, topology.getCompositeSurfaceCollection(), tolerance);

    std::set<std::pair<std::size_t, std::size_t>> coincidentPairs;
    for (auto& [indices, overlap] : overlaps)
    {
        auto [index, otherIndex] = indices;
        auto areNeighbours = shareBoundaryEdge(topology.getSurface(surfaces[index].id),
                                               topology.getSurface(surfaces[otherIndex].id));
        auto requiredCount = areNeighbours ? MINIMUM_NEIGHBOUR_OVERLAP * surfaces[index].samples.size() : 1.0;
        if (overlap.sampleCount >= requiredCount) coincidentPairs.insert(std::minmax(index, otherIndex));
    }

    auto liesWhollyOnFacingOpposite = [&](std::size_t index, std::size_t otherIndex)
    {
        auto overlap = overlaps.find({index, otherIndex});
        return overlap != overlaps.end() && overlap->second.oppositeNormalCount == surfaces[index].samples.size();
    };

    CoincidentSurfaces result;
    std::set<std::string> slitSurfaceIds;
    auto canBeInSlit = [&](const std::string& surfaceId)
    {
        return topology.getCompositeSurfaceCollection().getCompositeId(surfaceId) == surfaceId &&
               !slitSurfaceIds.contains(surfaceId);
    };
    for (auto [index0, index1] : coincidentPairs)
    {
        std::array<std::string, 2> pair{surfaces[index0].id, surfaces[index1].id};

        std::optional<std::vector<Topology3D::CoincidentEdges>> coincidentEdges;
        if (std::ranges::all_of(pair, canBeInSlit) && liesWhollyOnFacingOpposite(index0, index1) &&
            liesWhollyOnFacingOpposite(index1, index0))
        {
            coincidentEdges = matchSlitBoundaries(geometry, topology, pair, tolerance);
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

/// Every surface with its samples, sorted by id, so that the result does not depend on hash order.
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

/// The cosine between the sample's normal and the surface's, when the sample
/// lies on the surface and the two are parallel.
std::optional<double> normalCosineWhereCoincident(const Geometry3D::ISurface3D& surface,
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

Overlaps findOverlaps(const std::vector<SampledSurface>& surfaces,
                      const Topology3D::CompositeSurfaceCollection& composites,
                      double tolerance)
{
    std::vector<const Geometry3D::ISurface3D*> geometrySurfaces;
    for (auto& surface : surfaces)
        geometrySurfaces.push_back(surface.surface);
    NearbySurfaceIndex nearbySurfaceIndex(geometrySurfaces, tolerance);

    Overlaps overlaps;
    for (std::size_t index = 0; index < surfaces.size(); ++index)
    {
        auto& compositeId = composites.getCompositeId(surfaces[index].id);
        for (auto& sample : surfaces[index].samples)
        {
            for (auto otherIndex : nearbySurfaceIndex.findNear(sample.point))
            {
                auto& other = surfaces[otherIndex];
                if (composites.getCompositeId(other.id) == compositeId) continue;
                auto cosine = normalCosineWhereCoincident(*other.surface, sample, tolerance);
                if (!cosine) continue;
                auto& overlap = overlaps[{index, otherIndex}];
                ++overlap.sampleCount;
                if (*cosine < 0.0) ++overlap.oppositeNormalCount;
            }
        }
    }
    return overlaps;
}

bool shareBoundaryEdge(const Topology3D::Surface3D& surface0, const Topology3D::Surface3D& surface1)
{
    return std::ranges::find_first_of(surface0.getBoundaryEdgeIds(), surface1.getBoundaryEdgeIds()) !=
           surface0.getBoundaryEdgeIds().end();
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
/// the two surfaces match one to one and close at one edge or more; there is
/// no pair when they share every edge. Nullopt when the surfaces are no slit.
std::optional<std::vector<Topology3D::CoincidentEdges>> matchSlitBoundaries(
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

    // Where a shared edge bounds other surfaces too, the two may separate two
    // solids; one they have to themselves is the closed end of a slit.
    auto boundsOnlyThisPair = [&](const std::string& edgeId)
    {
        return std::ranges::all_of(topology.getEdge(edgeId).getAdjacentSurfaceIds(), [&](const std::string& surfaceId)
                                   { return std::ranges::find(surfaceIds, surfaceId) != surfaceIds.end(); });
    };

    bool hasClosedEnd = false;
    std::vector<Topology3D::CoincidentEdges> coincidentEdges;
    for (auto& edgeId : edgeIds)
    {
        auto match = std::ranges::find(unmatchedIds, edgeId);
        if (match != unmatchedIds.end())
        {
            hasClosedEnd = hasClosedEnd || boundsOnlyThisPair(edgeId);
            unmatchedIds.erase(match);
            continue;
        }

        match = std::ranges::find_if(unmatchedIds, [&](const std::string& otherId)
                                     { return followSameCurve(*geometry.getEdge(edgeId), *geometry.getEdge(otherId), tolerance); });
        if (match == unmatchedIds.end()) return std::nullopt;
        coincidentEdges.push_back(
            {{edgeId, *match}, runOppositeWays(geometry, topology.getEdge(edgeId), topology.getEdge(*match))});
        unmatchedIds.erase(match);
    }
    if (!hasClosedEnd) return std::nullopt;
    return coincidentEdges;
}

} // namespace

} // namespace Meshing
