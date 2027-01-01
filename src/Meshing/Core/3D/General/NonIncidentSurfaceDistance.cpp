#include "Meshing/Core/3D/General/NonIncidentSurfaceDistance.h"

#include "Common/BoundingBox2D.h"
#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Geometry/3D/Base/IEdge3D.h"
#include "Geometry/3D/Base/ISurface3D.h"
#include "Topology/SeamCollection.h"
#include "Topology/Topology3D.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <set>
#include <unordered_map>

namespace Meshing
{

namespace
{

// Coarse samples per edge and per surface parameter direction. The surface
// samples sit at cell centres, the edge samples at the interval ends.
constexpr std::size_t COARSE_INTERVALS = 8;

// Refinement stops once the cell is this fraction of the distance: the result
// sizes a protecting ball, which does not need the distance to more digits.
constexpr double CONVERGENCE_FRACTION = 0.01;
constexpr int MAXIMUM_HALVINGS = 12;

using SampledEdge = NonIncidentSurfaceDistance::SampledEdge;
using SampledSurface = NonIncidentSurfaceDistance::SampledSurface;
using EdgeSample = NonIncidentSurfaceDistance::EdgeSample;
using SurfaceSample = NonIncidentSurfaceDistance::SurfaceSample;

SampledEdge sampleEdge(const Geometry3D::IEdge3D& edge);
std::vector<SurfaceSample> sampleSurface(const Geometry3D::ISurface3D& surface, Point2D& parameterStep);
std::unordered_map<std::string, std::vector<std::string>> cornerIdsByComposite(const Topology3D::Topology3D& topology);
template <typename Sample>
Eigen::AlignedBox3d boxAroundCells(const std::vector<Sample>& samples);
template <typename Sample>
double nearestSampleDistance(const std::vector<Sample>& samples, const Point3D& point);
double refineOnEdge(const SampledEdge& edge, const EdgeSample& sample, const Point3D& point, double best);
bool isWithinTrimmedBoundaryCached(const SampledSurface& surface, double u, double v);
double refineOnSurface(const SampledSurface& surface, const SurfaceSample& sample, const Point3D& point, double best);

} // namespace

NonIncidentSurfaceDistance::NonIncidentSurfaceDistance(const Geometry3D::GeometryCollection3D& geometry,
                                                       const Topology3D::Topology3D& topology)
{
    std::unordered_map<std::string, std::size_t> edgeIndexOf;
    for (auto& edgeId : topology.getAllEdgeIds())
    {
        if (topology.getSeamCollection().isSeamTwin(edgeId)) continue;
        auto edge = geometry.getEdge(edgeId);
        if (edge->isDegenerate()) continue;
        edgeIndexOf[edgeId] = edges_.size();
        edges_.push_back(sampleEdge(*edge));
    }

    auto compositeCornerIds = cornerIdsByComposite(topology);
    auto& composites = topology.getCompositeSurfaceCollection();
    for (auto& surfaceId : topology.getAllSurfaceIds())
    {
        auto& topologySurface = topology.getSurface(surfaceId);
        auto surfaceIndex = surfaces_.size();
        for (auto& cornerId : compositeCornerIds.at(composites.getCompositeId(surfaceId)))
            surfaceIndicesByCornerId_[cornerId].push_back(surfaceIndex);
        for (auto& edgeId : topologySurface.getBoundaryEdgeIds())
        {
            auto found = edgeIndexOf.find(edgeId);
            if (found != edgeIndexOf.end()) edges_[found->second].surfaceIndices.push_back(surfaceIndex);
        }
        SampledSurface sampled{geometry.getSurface(surfaceId), {}, {}};
        sampled.samples = sampleSurface(*sampled.surface, sampled.parameterStep);
        surfaces_.push_back(std::move(sampled));
    }

    std::vector<Eigen::AlignedBox3d> boxes;
    for (auto& edge : edges_)
        boxes.push_back(boxAroundCells(edge.samples));
    for (auto& surface : surfaces_)
        boxes.push_back(boxAroundCells(surface.samples));
    tree_ = BoundingBoxTree(boxes);
}

double NonIncidentSurfaceDistance::distance(const Point3D& point, const std::vector<std::string>& cornerIds) const
{
    std::set<std::size_t> incidentSurfaces;
    for (auto& cornerId : cornerIds)
    {
        auto found = surfaceIndicesByCornerId_.find(cornerId);
        if (found != surfaceIndicesByCornerId_.end()) incidentSurfaces.insert(found->second.begin(), found->second.end());
    }
    auto isIncident = [&](std::size_t surfaceIndex)
    { return incidentSurfaces.contains(surfaceIndex); };
    // Constraining: a surface that counts, containing no named corner, or an edge
    // bounding such a surface. By index in tree_.
    auto isConstraining = [&](std::size_t index)
    {
        if (index >= edges_.size()) return !isIncident(index - edges_.size());
        return !std::ranges::all_of(edges_[index].surfaceIndices, isIncident);
    };

    // Every coarse sample is itself a point of a constraining surface, so the
    // nearest of them bounds the answer before anything is refined.
    double best = std::numeric_limits<double>::infinity();
    tree_.visitWithin(point, best, [&](std::size_t index)
                      {
                          if (!isConstraining(index)) return;
                          best = std::min(best, index < edges_.size() ?
                                                    nearestSampleDistance(edges_[index].samples, point) :
                                                    nearestSampleDistance(surfaces_[index - edges_.size()].samples, point)); });

    // Only the final bound tells which items have samples worth refining.
    std::vector<std::size_t> candidates;
    tree_.visitWithin(point, best, [&](std::size_t index)
                      {
                          if (isConstraining(index)) candidates.push_back(index); });

    // A sample is worth refining only while its cell could still hold a point
    // nearer than the best found. Edges go first: they settle the trimmed
    // boundary, and lower the bound the surface interiors have to beat. The
    // order is fixed because where a refinement stops depends on the best so far.
    std::ranges::sort(candidates);
    for (auto index : candidates)
    {
        if (index < edges_.size())
        {
            auto& edge = edges_[index];
            for (auto& sample : edge.samples)
                if ((sample.point - point).norm() - sample.cellRadius < best)
                    best = std::min(best, refineOnEdge(edge, sample, point, best));
            continue;
        }
        auto& surface = surfaces_[index - edges_.size()];
        for (auto& sample : surface.samples)
            if ((sample.point - point).norm() - sample.cellRadius < best)
                best = std::min(best, refineOnSurface(surface, sample, point, best));
    }
    return best;
}

namespace
{

/// The edge at the ends of COARSE_INTERVALS equal parameter intervals. A
/// sample's cell reaches half way to each neighbour.
SampledEdge sampleEdge(const Geometry3D::IEdge3D& edge)
{
    auto [start, end] = edge.getParameterBounds();
    SampledEdge sampled{&edge, (end - start) / static_cast<double>(COARSE_INTERVALS), {}};
    for (std::size_t i = 0; i <= COARSE_INTERVALS; ++i)
    {
        auto parameter = start + static_cast<double>(i) * sampled.parameterStep;
        sampled.samples.push_back({parameter, edge.getPoint(parameter), 0.0});
    }
    for (std::size_t i = 0; i <= COARSE_INTERVALS; ++i)
    {
        auto& sample = sampled.samples[i];
        if (i > 0) sample.cellRadius = (sample.point - sampled.samples[i - 1].point).norm() / 2.0;
        if (i < COARSE_INTERVALS)
            sample.cellRadius = std::max(sample.cellRadius, (sample.point - sampled.samples[i + 1].point).norm() / 2.0);
    }
    return sampled;
}

/// The surface at the centres of a COARSE_INTERVALS-square parameter grid,
/// keeping the samples inside the trimmed boundary. A sample's cell reaches
/// half way to each of its eight neighbours.
std::vector<SurfaceSample> sampleSurface(const Geometry3D::ISurface3D& surface, Point2D& parameterStep)
{
    auto bounds = surface.getParameterBounds();
    parameterStep = Point2D((bounds.getUMax() - bounds.getUMin()) / static_cast<double>(COARSE_INTERVALS),
                            (bounds.getVMax() - bounds.getVMin()) / static_cast<double>(COARSE_INTERVALS));
    if (!std::isfinite(parameterStep.x()) || !std::isfinite(parameterStep.y())) return {};

    auto count = static_cast<int>(COARSE_INTERVALS);
    auto parametersAt = [&](int column, int row)
    {
        return Point2D(bounds.getUMin() + (column + 0.5) * parameterStep.x(),
                       bounds.getVMin() + (row + 0.5) * parameterStep.y());
    };
    std::vector<Point3D> grid;
    for (int row = 0; row < count; ++row)
        for (int column = 0; column < count; ++column)
        {
            auto parameters = parametersAt(column, row);
            grid.push_back(surface.getPoint(parameters.x(), parameters.y()));
        }

    std::vector<SurfaceSample> samples;
    for (int row = 0; row < count; ++row)
        for (int column = 0; column < count; ++column)
        {
            auto parameters = parametersAt(column, row);
            if (!surface.isUVWithinTrimmedBoundary(parameters.x(), parameters.y())) continue;

            auto& centre = grid[row * count + column];
            double cellRadius = 0.0;
            for (int neighbourRow = std::max(row - 1, 0); neighbourRow <= std::min(row + 1, count - 1); ++neighbourRow)
                for (int neighbourColumn = std::max(column - 1, 0); neighbourColumn <= std::min(column + 1, count - 1);
                     ++neighbourColumn)
                    cellRadius = std::max(cellRadius, (grid[neighbourRow * count + neighbourColumn] - centre).norm() / 2.0);
            samples.push_back({parameters, centre, cellRadius});
        }
    return samples;
}

/// The corners of every surface, pooled per composite: a surface counts as
/// incident when any member of its composite contains the corner. A surface in
/// no composite keeps its own corners.
std::unordered_map<std::string, std::vector<std::string>> cornerIdsByComposite(const Topology3D::Topology3D& topology)
{
    auto& composites = topology.getCompositeSurfaceCollection();
    std::unordered_map<std::string, std::vector<std::string>> cornerIds;
    for (auto& surfaceId : topology.getAllSurfaceIds())
    {
        auto& pooled = cornerIds[composites.getCompositeId(surfaceId)];
        for (auto& cornerId : topology.getSurface(surfaceId).getCornerIds())
            if (std::ranges::find(pooled, cornerId) == pooled.end()) pooled.push_back(cornerId);
    }
    return cornerIds;
}

/// A box around every sample's cell; empty without samples.
template <typename Sample>
Eigen::AlignedBox3d boxAroundCells(const std::vector<Sample>& samples)
{
    Eigen::AlignedBox3d box;
    for (auto& sample : samples)
    {
        Point3D reach = Point3D::Constant(sample.cellRadius);
        box.extend(sample.point - reach).extend(sample.point + reach);
    }
    return box;
}

/// Infinity without samples.
template <typename Sample>
double nearestSampleDistance(const std::vector<Sample>& samples, const Point3D& point)
{
    double nearest = std::numeric_limits<double>::infinity();
    for (auto& sample : samples)
        nearest = std::min(nearest, (sample.point - point).norm());
    return nearest;
}

/// The distance from @p point to the edge near @p sample: steps to the nearer
/// of the two points half a cell either side, halves the cell, and repeats.
/// Gives up once the cell can no longer hold a point nearer than @p best.
double refineOnEdge(const SampledEdge& edge, const EdgeSample& sample, const Point3D& point, double best)
{
    auto [lower, upper] = std::minmax(edge.edge->getParameterBounds().first, edge.edge->getParameterBounds().second);
    auto parameter = sample.parameter;
    auto nearest = (sample.point - point).norm();
    auto step = edge.parameterStep / 2.0;
    auto cellRadius = sample.cellRadius;
    for (int halving = 0; halving < MAXIMUM_HALVINGS; ++halving)
    {
        if (nearest - cellRadius >= best || cellRadius < CONVERGENCE_FRACTION * std::min(nearest, best)) break;

        auto centre = parameter;
        for (auto offset : {-step, step})
        {
            auto candidate = std::clamp(centre + offset, lower, upper);
            auto candidateDistance = (edge.edge->getPoint(candidate) - point).norm();
            if (candidateDistance >= nearest) continue;
            nearest = candidateDistance;
            parameter = candidate;
        }
        step /= 2.0;
        cellRadius /= 2.0;
    }
    return nearest;
}

/// The surface's isUVWithinTrimmedBoundary, asked only once per (u, v).
bool isWithinTrimmedBoundaryCached(const SampledSurface& surface, double u, double v)
{
    auto& answers = surface.trimAnswersByParameters;
    auto found = answers.find({u, v});
    if (found != answers.end()) return found->second;

    auto within = surface.surface->isUVWithinTrimmedBoundary(u, v);
    answers.emplace(std::pair(u, v), within);
    return within;
}

/// As refineOnEdge, over the eight points half a cell around the current one
/// in the surface's parameter plane. Only points inside the trimmed boundary
/// are stepped to, so the result is always the distance to a point of the
/// trimmed surface.
double refineOnSurface(const SampledSurface& surface, const SurfaceSample& sample, const Point3D& point, double best)
{
    static constexpr std::array<std::array<double, 2>, 8> OFFSETS{
        {{-1.0, -1.0}, {0.0, -1.0}, {1.0, -1.0}, {-1.0, 0.0}, {1.0, 0.0}, {-1.0, 1.0}, {0.0, 1.0}, {1.0, 1.0}}};

    auto bounds = surface.surface->getParameterBounds();
    auto parameters = sample.parameters;
    auto nearest = (sample.point - point).norm();
    Point2D step = surface.parameterStep / 2.0;
    auto cellRadius = sample.cellRadius;
    for (int halving = 0; halving < MAXIMUM_HALVINGS; ++halving)
    {
        if (nearest - cellRadius >= best || cellRadius < CONVERGENCE_FRACTION * std::min(nearest, best)) break;

        auto centre = parameters;
        for (auto& offset : OFFSETS)
        {
            auto u = std::clamp(centre.x() + offset[0] * step.x(), bounds.getUMin(), bounds.getUMax());
            auto v = std::clamp(centre.y() + offset[1] * step.y(), bounds.getVMin(), bounds.getVMax());
            auto candidateDistance = (surface.surface->getPoint(u, v) - point).norm();
            if (candidateDistance >= nearest || !isWithinTrimmedBoundaryCached(surface, u, v)) continue;
            nearest = candidateDistance;
            parameters = Point2D(u, v);
        }
        step /= 2.0;
        cellRadius /= 2.0;
    }
    return nearest;
}

} // namespace

} // namespace Meshing
