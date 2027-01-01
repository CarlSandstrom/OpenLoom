#include "Meshing/Core/3D/General/SurfaceTessellation.h"

#include "Common/BoundingBox2D.h"
#include "Geometry/3D/Base/ISurface3D.h"

#include "spdlog/spdlog.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <utility>
#include <vector>

namespace Meshing
{

namespace
{

// Every sample is shifted by a fraction of a cell. An evenly spaced grid lands on the
// round-number coordinates CAD geometry favours (a box face's centre, a hole's centre), and a
// segment crossing exactly at a grid vertex is rejected by segmentCrossesTriangle as touching
// rather than crossing (OPE-169).
//
// U and V get different jitter: with equal jitter every cell diagonal falls on u_local == v_local,
// and a point with u == v (e.g. the circumcenter of a right triangle with legs on the axes) would
// sit exactly on a diagonal edge.
//
// Both are long decimals because cell sizes are often round, being a side's own length over a count, and
// a short decimal of a round cell is a round coordinate again. Nothing else is special about the values.
constexpr double GRID_JITTER_U = 0.38196601125;
constexpr double GRID_JITTER_V = 0.61414213562;

// Where the trim curves are not known, the surface's own trim-following triangulation is added to the
// grid, at this fraction of the cell as its deflection: the grid alone then misses a face narrower than
// a cell. The deflection must stay small, or the triangulation's chords sag far more than the grid's and
// the two disagree about which side of the surface a point lies on, producing excess faces (OPE-257). It
// was measured as a length, 0.015 of the minimum edge length, so this factor follows the cell factor in
// WeightedDualRestriction.
constexpr double TRIM_FOLLOWING_DEFLECTION_FACTOR = 0.0075;

// One parameter direction of the sampling grid.
struct SampledDirection
{
    double minimum = 0.0;
    double maximum = 0.0;
    bool periodic = false;
    size_t columns = 0; // distinct sample columns
    size_t cells = 0;   // grid cells between them
    double jitter = 0.0;

    double parameterAt(size_t column) const
    {
        // Periodic: columns spread evenly (plus jitter) around the whole period, never on
        // minimum/maximum, which is an arbitrary cut. Non-periodic: the first column lies a
        // fraction of a cell before minimum and the last past maximum, so the cells cover the
        // whole interval. Jittering inward left a band up to a cell wide along the minimum edge,
        // exactly where a crease sits.
        if (periodic)
        {
            return minimum +
                   (maximum - minimum) * (static_cast<double>(column) + jitter) / static_cast<double>(columns);
        }
        return minimum +
               (maximum - minimum) * (static_cast<double>(column) + jitter - 1.0) / static_cast<double>(columns - 2);
    }

    double cellSize() const { return (maximum - minimum) / static_cast<double>(periodic ? columns : columns - 2); }

    // The column at a position counted from column 0: wrapped around in a periodic direction, nullopt
    // off either end of the grid otherwise.
    std::optional<size_t> columnAt(std::ptrdiff_t position) const
    {
        auto count = static_cast<std::ptrdiff_t>(columns);
        if (periodic) return static_cast<size_t>((position % count + count) % count);
        if (position < 0 || position >= count) return std::nullopt;
        return static_cast<size_t>(position);
    }
};

// The point each rim collapses to, for a rim that is a single point (a sphere's pole, a cone's apex).
struct Poles
{
    std::optional<Point3D> atUMin;
    std::optional<Point3D> atUMax;
    std::optional<Point3D> atVMin;
    std::optional<Point3D> atVMax;
};

using TrimCurveBounds = std::optional<std::vector<Common::BoundingBox2D>>; // nullopt: the curves are not known

// The sampled points of the whole UV grid, which of them lie within the surface's trim boundary, and
// which cells a trim curve may pass through, all in row-major (u column, v column) order. A cell has
// the index of the sample at its lower corner.
struct SampleGrid
{
    SampledDirection u;
    SampledDirection v;
    Poles poles;
    std::vector<Point3D> points;
    std::vector<bool> withinTrim;
    std::vector<bool> cellTouchedByTrimCurveBox;

    size_t index(size_t uColumn, size_t vColumn) const { return uColumn * v.columns + vColumn; }
};

// Consecutive columns of one direction, both ends included, by position counted from column 0. A
// position off the grid stands for the column it wraps to in a periodic direction.
struct ColumnRange
{
    std::ptrdiff_t first = 0;
    std::ptrdiff_t last = 0;
};

// One sample of the grid, by its two columns.
struct Sample
{
    size_t uColumn = 0;
    size_t vColumn = 0;
};

// The triangles of a tessellation and, for each, the surface parameters at its three vertices.
struct ParameterizedTriangles
{
    std::vector<TriangleSoupIndex::Triangle> triangles;
    std::vector<std::array<Point2D, 3>> parameters;
};

struct Periodicity
{
    bool inU = false;
    bool inV = false;
};

// The surface image of a straight parameter segment.
struct IsoLineShape
{
    double length = 0.0;
    double turn = 0.0; // how far its direction turns in all, in radians
};

// The surface's length and turn along each parameter direction.
struct DirectionShapes
{
    IsoLineShape u;
    IsoLineShape v;
};

// Samples between the rims of each direction. A non-periodic one gets two more columns, past its rims.
struct SampleCounts
{
    size_t u = 0;
    size_t v = 0;
};

SampledDirection sampledDirection(double minimum, double maximum, bool periodic, size_t sampleCount, double jitter);
double estimateDiameter(const Geometry3D::ISurface3D& surface, const Common::BoundingBox2D& bounds);
DirectionShapes estimateDirectionShapes(const Geometry3D::ISurface3D& surface, const Common::BoundingBox2D& bounds);
IsoLineShape measureIsoLine(const Geometry3D::ISurface3D& surface, const Point2D& start, const Point2D& end);
SampleCounts sampleCountsFor(const DirectionShapes& shapes, double targetCellSize);
size_t minimumSamplesFor(double turn);
Periodicity detectPeriodicity(const Geometry3D::ISurface3D& surface, const Common::BoundingBox2D& bounds,
                              double diameter);
Poles findPoles(const Geometry3D::ISurface3D& surface, const Common::BoundingBox2D& bounds, double diameter);
SampleGrid buildSampleGrid(const Geometry3D::ISurface3D& surface, const Poles& poles, const SampledDirection& u,
                           const SampledDirection& v, const TrimCurveBounds& trimCurveBounds);
Point3D pointContinuedPastRim(const Geometry3D::ISurface3D& surface, const Common::BoundingBox2D& bounds,
                              const Poles& poles, double u, double v);
void classifySamples(const Geometry3D::ISurface3D& surface, const TrimCurveBounds& trimCurveBounds, SampleGrid& grid);
std::vector<bool> findSamplesNear(const std::vector<Common::BoundingBox2D>& trimCurveBounds, const SampleGrid& grid);
std::vector<bool> findCellsTouchedByBoxes(const std::vector<Common::BoundingBox2D>& trimCurveBounds,
                                          const SampleGrid& grid);
ColumnRange cellRangeTouching(const SampledDirection& direction, double minimum, double maximum);
std::vector<size_t> columnsIn(const SampledDirection& direction, const ColumnRange& range);
void markEveryCombination(const std::vector<size_t>& uColumns, const std::vector<size_t>& vColumns,
                          const SampleGrid& grid, std::vector<bool>& marks);
std::vector<Sample> collectRegion(const Sample& start, const SampleGrid& grid, std::vector<bool>& visited);
ParameterizedTriangles emitTriangles(const SampleGrid& grid);
Point2D parametersOf(const SampleGrid& grid, size_t uColumn, size_t vColumn);
void appendTriangulation(const Geometry3D::SurfaceTriangulation& triangulation, ParameterizedTriangles& emitted);

} // namespace

void SurfaceTessellation::build(const Geometry3D::ISurface3D& surface, double targetCellSize)
{
    if (targetCellSize <= 0.0)
    {
        triangles_.build({}); // no tessellation at all, not even a previous one
        triangleParameters_.clear();
        return;
    }

    auto bounds = surface.getParameterBounds();
    auto diameter = estimateDiameter(surface, bounds);
    auto shapes = estimateDirectionShapes(surface, bounds);
    auto periodicity = detectPeriodicity(surface, bounds, diameter);
    auto sampleCounts = sampleCountsFor(shapes, targetCellSize);
    spdlog::debug("SurfaceTessellation: {} -- corner diameter {}, lengths {} x {}, turns {} x {}, {} x {} samples",
                  surface.getId(), diameter, shapes.u.length, shapes.v.length, shapes.u.turn, shapes.v.turn,
                  sampleCounts.u, sampleCounts.v);

    auto u = sampledDirection(bounds.getUMin(), bounds.getUMax(), periodicity.inU, sampleCounts.u, GRID_JITTER_U);
    auto v = sampledDirection(bounds.getVMin(), bounds.getVMax(), periodicity.inV, sampleCounts.v, GRID_JITTER_V);

    auto poles = findPoles(surface, bounds, diameter);
    auto trimCurveBounds = surface.getTrimCurveBounds(u.cellSize(), v.cellSize());
    auto parameterizedTriangles = emitTriangles(buildSampleGrid(surface, poles, u, v, trimCurveBounds));
    if (!trimCurveBounds)
    {
        auto triangulation = surface.triangulateTrimmedPatch(TRIM_FOLLOWING_DEFLECTION_FACTOR * targetCellSize);
        if (triangulation) appendTriangulation(*triangulation, parameterizedTriangles);
    }
    triangles_.build(parameterizedTriangles.triangles);
    triangleParameters_ = std::move(parameterizedTriangles.parameters);
}

std::vector<SurfaceTessellation::Crossing> SurfaceTessellation::findCrossings(const Point3D& segmentStart,
                                                                              const Point3D& segmentEnd,
                                                                              const Point3D& target) const
{
    std::vector<Crossing> crossings;
    for (auto& crossing : triangles_.findCrossings(segmentStart, segmentEnd, target))
    {
        auto& parameters = triangleParameters_[crossing.triangleIndex];
        auto& weights = crossing.barycentricWeights;
        Point2D uv = weights[0] * parameters[0] + weights[1] * parameters[1] + weights[2] * parameters[2];
        crossings.push_back({crossing.point, uv});
    }
    return crossings;
}

namespace
{

// A periodic direction is a closed loop (the last cell wraps back to column 0); a non-periodic one
// is an open strip with two extra columns just past each end.
SampledDirection sampledDirection(double minimum, double maximum, bool periodic, size_t sampleCount, double jitter)
{
    SampledDirection direction;
    direction.minimum = minimum;
    direction.maximum = maximum;
    direction.periodic = periodic;
    direction.columns = periodic ? sampleCount : sampleCount + 2;
    direction.cells = periodic ? direction.columns : direction.columns - 1;
    direction.jitter = jitter;
    return direction;
}

// Rough characteristic size of the surface's parameter-bounds footprint: the largest distance
// between the four corners of the parameter rectangle. It collapses on a closed surface, whose
// corners coincide, so it sets only the periodicity tolerance; estimateDirectionShapes sizes the grid.
double estimateDiameter(const Geometry3D::ISurface3D& surface, const Common::BoundingBox2D& bounds)
{
    std::array<Point3D, 4> corners = {
        surface.getPoint(bounds.getUMin(), bounds.getVMin()), surface.getPoint(bounds.getUMax(), bounds.getVMin()),
        surface.getPoint(bounds.getUMin(), bounds.getVMax()), surface.getPoint(bounds.getUMax(), bounds.getVMax())};

    double maximumDistance = 0.0;
    for (int i = 0; i < 4; ++i)
    {
        for (int j = i + 1; j < 4; ++j)
        {
            maximumDistance = std::max(maximumDistance, (corners[i] - corners[j]).norm());
        }
    }

    return maximumDistance > 0.0 ? maximumDistance : 1.0;
}

// The lengths and turns the sampling grid has to resolve: the largest of a few iso-lines in each
// direction. A full cylinder band's corners lie a height apart, but its u-lines run its whole
// circumference (OPE-254). Lines sit at interior fractions of the other parameter, away from degenerate
// pole edges, and span the full parameter rectangle as the grid does.
DirectionShapes estimateDirectionShapes(const Geometry3D::ISurface3D& surface, const Common::BoundingBox2D& bounds)
{
    constexpr int ISO_LINES_PER_DIRECTION = 5;

    auto extend = [](IsoLineShape& largest, const IsoLineShape& isoLine)
    {
        largest.length = std::max(largest.length, isoLine.length);
        largest.turn = std::max(largest.turn, isoLine.turn);
    };

    DirectionShapes shapes;
    for (int line = 0; line < ISO_LINES_PER_DIRECTION; ++line)
    {
        auto fraction = (line + 0.5) / ISO_LINES_PER_DIRECTION;
        auto u = bounds.getUMin() + fraction * (bounds.getUMax() - bounds.getUMin());
        auto v = bounds.getVMin() + fraction * (bounds.getVMax() - bounds.getVMin());
        extend(shapes.u, measureIsoLine(surface, {bounds.getUMin(), v}, {bounds.getUMax(), v}));
        extend(shapes.v, measureIsoLine(surface, {u, bounds.getVMin()}, {u, bounds.getVMax()}));
    }
    return shapes;
}

// Measured on a polyline of chords. The length underestimates the true one; at this many chords a full
// circle comes out under 0.05% short. The turn is the sum of the angles between successive chords.
IsoLineShape measureIsoLine(const Geometry3D::ISurface3D& surface, const Point2D& start, const Point2D& end)
{
    constexpr int CHORD_COUNT = 64;
    // The direction of a chord this short, as a fraction of the line, is rounding noise. They occur at poles.
    constexpr double SHORTEST_CHORD_FRACTION = 1e-6;

    IsoLineShape shape;
    std::array<Vector3D, CHORD_COUNT> chords;
    auto previousPoint = surface.getPoint(start.x(), start.y());
    for (int i = 0; i < CHORD_COUNT; ++i)
    {
        Point2D parameters = start + (end - start) * (static_cast<double>(i + 1) / CHORD_COUNT);
        auto point = surface.getPoint(parameters.x(), parameters.y());
        chords[i] = point - previousPoint;
        shape.length += chords[i].norm();
        previousPoint = point;
    }

    std::optional<Vector3D> previousChord;
    for (auto& chord : chords)
    {
        if (chord.norm() <= SHORTEST_CHORD_FRACTION * shape.length) continue;
        if (previousChord) shape.turn += std::atan2(previousChord->cross(chord).norm(), previousChord->dot(chord));
        previousChord = chord;
    }
    // There is one angle fewer than there are chords, so a full circle would come out an angle short.
    shape.turn *= static_cast<double>(CHORD_COUNT) / (CHORD_COUNT - 1);
    return shape;
}

// Cells of targetCellSize in both directions, unless that takes more samples than the cap; then both
// counts shrink by the same factor, so cells stay square, except that neither goes below its minimum.
SampleCounts sampleCountsFor(const DirectionShapes& shapes, double targetCellSize)
{
    // Bounds memory and cost, which are proportional to the product of the counts. The two columns
    // past the rims of a non-periodic direction come on top; they at most double it, when a direction
    // has the minimum count.
    constexpr size_t MAXIMUM_SAMPLES = 160000;

    SampleCounts minimumCounts{minimumSamplesFor(shapes.u.turn), minimumSamplesFor(shapes.v.turn)};
    auto samplesAlong = [targetCellSize](double length)
    { return static_cast<size_t>(std::ceil(length / targetCellSize)); };
    SampleCounts wantedCounts{std::max(minimumCounts.u, samplesAlong(shapes.u.length)),
                              std::max(minimumCounts.v, samplesAlong(shapes.v.length))};
    if (wantedCounts.u * wantedCounts.v <= MAXIMUM_SAMPLES) return wantedCounts;

    auto reduction =
        std::sqrt(static_cast<double>(wantedCounts.u) * static_cast<double>(wantedCounts.v) / MAXIMUM_SAMPLES);
    auto reduced = [reduction](size_t count)
    { return static_cast<size_t>(static_cast<double>(count) / reduction); };
    SampleCounts usedCounts{reduced(wantedCounts.u), reduced(wantedCounts.v)};
    if (usedCounts.u < minimumCounts.u)
    {
        usedCounts = {minimumCounts.u, std::clamp(MAXIMUM_SAMPLES / minimumCounts.u, minimumCounts.v, wantedCounts.v)};
    }
    else if (usedCounts.v < minimumCounts.v)
    {
        usedCounts = {std::clamp(MAXIMUM_SAMPLES / minimumCounts.v, minimumCounts.u, wantedCounts.u), minimumCounts.v};
    }
    spdlog::warn("SurfaceTessellation: sample cap reached -- {} x {} samples wanted for a target cell size of {}, "
                 "{} x {} used, so a crossing of a strongly curved part may be missed",
                 wantedCounts.u, wantedCounts.v, targetCellSize, usedCounts.u, usedCounts.v);
    return usedCounts;
}

// A small wall that turns far on too few samples becomes a few flat sheets: they miss the wall, and the
// samples past its rims lie over the wall on the other side of the gap. With 8 per full turn, a mesh of a
// keyhole whose wall turns 350 degrees still had missing faces; with 16 it had none (OPE-302).
size_t minimumSamplesFor(double turn)
{
    constexpr double SAMPLES_PER_FULL_TURN = 16.0;
    constexpr double ROUNDING_ALLOWANCE = 1e-6; // keeps a full circle at 16 samples, not 17
    constexpr double MINIMUM_SAMPLES = 2.0;

    auto samples = std::ceil(SAMPLES_PER_FULL_TURN * turn / (2.0 * std::numbers::pi) - ROUNDING_ALLOWANCE);
    return static_cast<size_t>(std::max(MINIMUM_SAMPLES, samples));
}

// ISurface3D has no periodicity query, so detect it: a periodic direction's two parameter extremes
// map to the same point (probed at the other direction's midpoint, to avoid corner and pole
// degeneracy). Without it a plain grid leaves a gap along a periodic surface's seam (OPE-171).
Periodicity detectPeriodicity(const Geometry3D::ISurface3D& surface, const Common::BoundingBox2D& bounds,
                              double diameter)
{
    constexpr double PERIODICITY_RELATIVE_TOLERANCE = 1e-6;
    double periodicityTolerance = PERIODICITY_RELATIVE_TOLERANCE * diameter;

    double uMin = bounds.getUMin();
    double uMax = bounds.getUMax();
    double vMin = bounds.getVMin();
    double vMax = bounds.getVMax();
    double midU = 0.5 * (uMin + uMax);
    double midV = 0.5 * (vMin + vMax);

    Periodicity periodicity;
    periodicity.inU = (surface.getPoint(uMin, midV) - surface.getPoint(uMax, midV)).norm() < periodicityTolerance;
    periodicity.inV = (surface.getPoint(midU, vMin) - surface.getPoint(midU, vMax)).norm() < periodicityTolerance;
    return periodicity;
}

// A rim is a pole when its iso-line has no length. Each pole is evaluated once, so that every sample
// placed on it is the same point to the last bit: evaluated per column they differ by rounding, which
// leaves a hole around the axis. A segment through the exact pole only touches triangles and is not found;
// the mesher never asks for one, because a pole is a CAD vertex and so a mesh node.
Poles findPoles(const Geometry3D::ISurface3D& surface, const Common::BoundingBox2D& bounds, double diameter)
{
    constexpr double POLE_RELATIVE_TOLERANCE = 1e-6;

    auto poleBetween = [&](const Point2D& start, const Point2D& end) -> std::optional<Point3D>
    {
        if (measureIsoLine(surface, start, end).length >= POLE_RELATIVE_TOLERANCE * diameter) return std::nullopt;
        return surface.getPoint(start.x(), start.y());
    };

    Point2D corner00(bounds.getUMin(), bounds.getVMin());
    Point2D corner10(bounds.getUMax(), bounds.getVMin());
    Point2D corner01(bounds.getUMin(), bounds.getVMax());
    Point2D corner11(bounds.getUMax(), bounds.getVMax());

    Poles poles;
    poles.atUMin = poleBetween(corner00, corner01);
    poles.atUMax = poleBetween(corner10, corner11);
    poles.atVMin = poleBetween(corner00, corner10);
    poles.atVMax = poleBetween(corner01, corner11);
    return poles;
}

SampleGrid buildSampleGrid(const Geometry3D::ISurface3D& surface, const Poles& poles, const SampledDirection& u,
                           const SampledDirection& v, const TrimCurveBounds& trimCurveBounds)
{
    SampleGrid grid;
    grid.u = u;
    grid.v = v;
    grid.poles = poles;
    grid.points.resize(u.columns * v.columns);
    grid.withinTrim.resize(u.columns * v.columns);

    auto bounds = surface.getParameterBounds();
    for (size_t uColumn = 0; uColumn < u.columns; ++uColumn)
    {
        double uParameter = u.parameterAt(uColumn);
        for (size_t vColumn = 0; vColumn < v.columns; ++vColumn)
        {
            double vParameter = v.parameterAt(vColumn);
            grid.points[grid.index(uColumn, vColumn)] =
                pointContinuedPastRim(surface, bounds, poles, uParameter, vParameter);
        }
    }
    classifySamples(surface, trimCurveBounds, grid);
    grid.cellTouchedByTrimCurveBox = trimCurveBounds ? findCellsTouchedByBoxes(*trimCurveBounds, grid) :
                                                       std::vector<bool>(grid.points.size(), false);
    return grid;
}

// The surface's point at (u, v), or, past the parameter bounds, the point reflection through the rim
// of the one as far inside. That continues the surface along its tangent; evaluating it there would not,
// because a spline past its domain is an extrapolated polynomial that soon strays far from it. Past a pole
// it is the pole itself: the surface ends there, and a reflection would lay a sheet above it.
Point3D pointContinuedPastRim(const Geometry3D::ISurface3D& surface, const Common::BoundingBox2D& bounds,
                              const Poles& poles, double u, double v)
{
    if (u < bounds.getUMin() && poles.atUMin) return *poles.atUMin;
    if (u > bounds.getUMax() && poles.atUMax) return *poles.atUMax;
    if (v < bounds.getVMin() && poles.atVMin) return *poles.atVMin;
    if (v > bounds.getVMax() && poles.atVMax) return *poles.atVMax;

    auto rimU = std::clamp(u, bounds.getUMin(), bounds.getUMax());
    auto rimV = std::clamp(v, bounds.getVMin(), bounds.getVMax());
    if (rimU == u && rimV == v) return surface.getPoint(u, v);

    return 2.0 * surface.getPoint(rimU, rimV) - surface.getPoint(2.0 * rimU - u, 2.0 * rimV - v);
}

// Only the samples near a trim curve are asked for one by one. No trim curve passes between two
// neighbours among the rest, so a connected region of them has one answer.
void classifySamples(const Geometry3D::ISurface3D& surface, const TrimCurveBounds& trimCurveBounds, SampleGrid& grid)
{
    auto isWithinTrim = [&surface, &grid](const Sample& sample)
    { return surface.isUVWithinTrimmedBoundary(grid.u.parameterAt(sample.uColumn), grid.v.parameterAt(sample.vColumn)); };

    // The samples to ask for one by one: all of them if the trim curves are not known.
    auto nearTrimCurve = trimCurveBounds ? findSamplesNear(*trimCurveBounds, grid) :
                                           std::vector<bool>(grid.points.size(), true);
    auto visited = nearTrimCurve;
    for (size_t uColumn = 0; uColumn < grid.u.columns; ++uColumn)
    {
        for (size_t vColumn = 0; vColumn < grid.v.columns; ++vColumn)
        {
            Sample sample{uColumn, vColumn};
            auto index = grid.index(uColumn, vColumn);
            if (nearTrimCurve[index]) grid.withinTrim[index] = isWithinTrim(sample);
            if (visited[index]) continue;

            auto regionWithinTrim = isWithinTrim(sample);
            for (auto& member : collectRegion(sample, grid, visited))
            {
                grid.withinTrim[grid.index(member.uColumn, member.vColumn)] = regionWithinTrim;
            }
        }
    }
}

// The samples at the corners of every cell a trim curve's box touches, and a margin of samples around
// them: OpenCASCADE classifies against its own polygon of the trim curves, which strays a little from
// them. One column is measured, not proven: leaving it out made no difference on clip-4 and Enclosure
// (OPE-247).
std::vector<bool> findSamplesNear(const std::vector<Common::BoundingBox2D>& trimCurveBounds, const SampleGrid& grid)
{
    constexpr std::ptrdiff_t MARGIN = 1;
    auto columnsAround = [](const SampledDirection& direction, double minimum, double maximum)
    {
        auto cells = cellRangeTouching(direction, minimum, maximum);
        auto lastCorner = cells.last + 1; // a cell is named by its lower corner
        return columnsIn(direction, {cells.first - MARGIN, lastCorner + MARGIN});
    };

    std::vector<bool> isNear(grid.points.size(), false);
    for (auto& box : trimCurveBounds)
    {
        markEveryCombination(columnsAround(grid.u, box.getUMin(), box.getUMax()),
                             columnsAround(grid.v, box.getVMin(), box.getVMax()), grid, isNear);
    }
    return isNear;
}

std::vector<bool> findCellsTouchedByBoxes(const std::vector<Common::BoundingBox2D>& trimCurveBounds,
                                          const SampleGrid& grid)
{
    std::vector<bool> isTouched(grid.points.size(), false);
    for (auto& box : trimCurveBounds)
    {
        markEveryCombination(columnsIn(grid.u, cellRangeTouching(grid.u, box.getUMin(), box.getUMax())),
                             columnsIn(grid.v, cellRangeTouching(grid.v, box.getVMin(), box.getVMax())), grid,
                             isTouched);
    }
    return isTouched;
}

// The cells that [minimum, maximum] touches, boundaries included, each by its lower column.
ColumnRange cellRangeTouching(const SampledDirection& direction, double minimum, double maximum)
{
    auto positionOf = [&direction](double parameter)
    { return (parameter - direction.parameterAt(0)) / direction.cellSize(); };
    return {static_cast<std::ptrdiff_t>(std::ceil(positionOf(minimum))) - 1,
            static_cast<std::ptrdiff_t>(std::floor(positionOf(maximum)))};
}

// The columns of the range that are on the grid, wrapped around in a periodic direction.
std::vector<size_t> columnsIn(const SampledDirection& direction, const ColumnRange& range)
{
    auto last = range.last;
    // One turn of a periodic direction already takes in every column.
    if (direction.periodic) last = std::min(last, range.first + static_cast<std::ptrdiff_t>(direction.columns) - 1);

    std::vector<size_t> columns;
    for (auto position = range.first; position <= last; ++position)
    {
        if (auto column = direction.columnAt(position)) columns.push_back(*column);
    }
    return columns;
}

void markEveryCombination(const std::vector<size_t>& uColumns, const std::vector<size_t>& vColumns,
                          const SampleGrid& grid, std::vector<bool>& marks)
{
    for (auto uColumn : uColumns)
    {
        for (auto vColumn : vColumns)
        {
            marks[grid.index(uColumn, vColumn)] = true;
        }
    }
}

// The unvisited samples connected to start through unvisited grid neighbours, start included. Marks
// them visited.
std::vector<Sample> collectRegion(const Sample& start, const SampleGrid& grid, std::vector<bool>& visited)
{
    constexpr std::array<std::array<std::ptrdiff_t, 2>, 4> NEIGHBOUR_STEPS = {{{-1, 0}, {1, 0}, {0, -1}, {0, 1}}};

    std::vector<Sample> region = {start};
    visited[grid.index(start.uColumn, start.vColumn)] = true;
    for (size_t next = 0; next < region.size(); ++next)
    {
        auto sample = region[next];
        for (auto& [uStep, vStep] : NEIGHBOUR_STEPS)
        {
            auto uColumn = grid.u.columnAt(static_cast<std::ptrdiff_t>(sample.uColumn) + uStep);
            auto vColumn = grid.v.columnAt(static_cast<std::ptrdiff_t>(sample.vColumn) + vStep);
            if (!uColumn || !vColumn || visited[grid.index(*uColumn, *vColumn)]) continue;

            visited[grid.index(*uColumn, *vColumn)] = true;
            region.push_back({*uColumn, *vColumn});
        }
    }
    return region;
}

// Two triangles per cell, split along the corner00--corner11 diagonal. The last cell of a periodic
// direction wraps back onto column 0, leaving no gap at the seam; its parameters are unwrapped
// (column `columns`, one period on from column 0), so interpolating across it stays continuous.
//
// A cell is kept if ANY corner is within the trim: requiring all four shrinks the tessellation
// inward by up to a cell and opens gaps near ordinary edges. A cell a trim curve passes through is kept
// too: a part of the face narrower than a cell can miss every corner (OPE-257). Over-including is safe,
// because WeightedDualRestriction tries every crossing and accepts one only within the true trimmed patch.
ParameterizedTriangles emitTriangles(const SampleGrid& grid)
{
    ParameterizedTriangles emitted;

    for (size_t uCell = 0; uCell < grid.u.cells; ++uCell)
    {
        auto uNext = (uCell + 1) % grid.u.columns;
        for (size_t vCell = 0; vCell < grid.v.cells; ++vCell)
        {
            auto vNext = (vCell + 1) % grid.v.columns;

            auto corner00 = grid.index(uCell, vCell);
            auto corner10 = grid.index(uNext, vCell);
            auto corner01 = grid.index(uCell, vNext);
            auto corner11 = grid.index(uNext, vNext);

            bool anyCornerWithinTrim = grid.withinTrim[corner00] || grid.withinTrim[corner10] ||
                                       grid.withinTrim[corner01] || grid.withinTrim[corner11];
            if (!anyCornerWithinTrim && !grid.cellTouchedByTrimCurveBox[corner00]) continue;

            auto parameters00 = parametersOf(grid, uCell, vCell);
            auto parameters10 = parametersOf(grid, uCell + 1, vCell);
            auto parameters01 = parametersOf(grid, uCell, vCell + 1);
            auto parameters11 = parametersOf(grid, uCell + 1, vCell + 1);

            emitted.triangles.push_back({grid.points[corner00], grid.points[corner10], grid.points[corner11]});
            emitted.parameters.push_back({parameters00, parameters10, parameters11});
            emitted.triangles.push_back({grid.points[corner00], grid.points[corner11], grid.points[corner01]});
            emitted.parameters.push_back({parameters00, parameters11, parameters01});
        }
    }

    return emitted;
}

// The parameters of the point sampled there. A sample past a pole lies on the pole, so its parameters are
// the rim's: interpolating towards ones past it would seed the exact crossing on the far side of the pole.
Point2D parametersOf(const SampleGrid& grid, size_t uColumn, size_t vColumn)
{
    auto u = grid.u.parameterAt(uColumn);
    auto v = grid.v.parameterAt(vColumn);
    if (grid.poles.atUMin) u = std::max(u, grid.u.minimum);
    if (grid.poles.atUMax) u = std::min(u, grid.u.maximum);
    if (grid.poles.atVMin) v = std::max(v, grid.v.minimum);
    if (grid.poles.atVMax) v = std::min(v, grid.v.maximum);
    return {u, v};
}

void appendTriangulation(const Geometry3D::SurfaceTriangulation& triangulation, ParameterizedTriangles& emitted)
{
    auto& points = triangulation.points;
    auto& parameters = triangulation.parameters;
    for (auto& triangle : triangulation.triangles)
    {
        emitted.triangles.push_back({points[triangle[0]], points[triangle[1]], points[triangle[2]]});
        emitted.parameters.push_back({parameters[triangle[0]], parameters[triangle[1]], parameters[triangle[2]]});
    }
}

} // namespace

} // namespace Meshing
