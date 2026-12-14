#include "Meshing/Core/3D/General/SurfaceTessellation.h"

#include "Common/BoundingBox2D.h"
#include "Common/Types.h"
#include "Geometry/3D/Base/ISurface3D.h"

#include <cmath>
#include <gtest/gtest.h>
#include <optional>
#include <utility>

using namespace Meshing;

// ============================================================================
// Mock surfaces
// ============================================================================

namespace
{

// A flat, fully-trimmed square [0, size] x [0, size] in the z = planeZ plane.
class MockPlanarSurface : public Geometry3D::ISurface3D
{
public:
    explicit MockPlanarSurface(double size, double planeZ = 0.0) :
        size_(size),
        planeZ_(planeZ)
    {
    }

    Point3D getPoint(double u, double v) const override { return Point3D(u, v, planeZ_); }

    Geometry3D::SurfaceDerivatives getFirstDerivatives(double u, double v) const override
    {
        return {getPoint(u, v), {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}};
    }

    std::optional<Vector3D> getNormal(double /*u*/, double /*v*/) const override { return Vector3D(0.0, 0.0, 1.0); }

    Common::BoundingBox2D getParameterBounds() const override
    {
        return Common::BoundingBox2D(0.0, size_, 0.0, size_);
    }

    std::optional<double> getGap(const Point3D& point) const override { return std::abs(point.z() - planeZ_); }

    std::optional<Point2D> projectPointToUnderlyingSurface(const Point3D& point) const override
    {
        return Point2D(point.x(), point.y());
    }

    std::optional<Point2D> projectPointToUnderlyingSurface(const Point3D& point,
                                                           const Point2D& /*seedUV*/) const override
    {
        return projectPointToUnderlyingSurface(point);
    }

    std::string getId() const override { return "planar"; }

private:
    double size_;
    double planeZ_;
};

// Same flat square, but with a circular hole cut out of its center -- mirrors
// the BoxWithHole scenario that motivated this class (OPE-169).
class MockPlanarSurfaceWithHole : public MockPlanarSurface
{
public:
    MockPlanarSurfaceWithHole(double size, double holeRadius) :
        MockPlanarSurface(size),
        holeCenter_(size / 2.0, size / 2.0, 0.0),
        holeRadius_(holeRadius)
    {
    }

    bool isUVWithinTrimmedBoundary(double u, double v) const override
    {
        return (getPoint(u, v) - holeCenter_).norm() >= holeRadius_;
    }

private:
    Point3D holeCenter_;
    double holeRadius_;
};

// The plane trimmed to a strip STRIP_WIDTH wide along v, at u in [stripStart, stripStart + STRIP_WIDTH]:
// far narrower than a coarse grid's cells, so no grid cell has a corner inside it. With a
// triangulation, the strip is covered by two triangles of its own.
class MockStripSurface : public MockPlanarSurface
{
public:
    static constexpr double STRIP_WIDTH = 0.02;

    MockStripSurface(double size, double stripStart, bool hasTriangulation) :
        MockPlanarSurface(size),
        stripStart_(stripStart),
        hasTriangulation_(hasTriangulation)
    {
    }

    bool isUVWithinTrimmedBoundary(double u, double /*v*/) const override
    {
        return u >= stripStart_ && u <= stripStart_ + STRIP_WIDTH;
    }

    std::optional<Geometry3D::SurfaceTriangulation> triangulateTrimmedPatch(double /*deflection*/) const override
    {
        if (!hasTriangulation_) return std::nullopt;

        Geometry3D::SurfaceTriangulation triangulation;
        auto stripEnd = stripStart_ + STRIP_WIDTH;
        auto vMax = getParameterBounds().getVMax();
        triangulation.parameters = {{stripStart_, 0.0}, {stripEnd, 0.0}, {stripEnd, vMax}, {stripStart_, vMax}};
        for (auto& parameters : triangulation.parameters)
        {
            triangulation.points.push_back(getPoint(parameters.x(), parameters.y()));
        }
        triangulation.triangles = {{0, 1, 2}, {0, 2, 3}};
        return triangulation;
    }

private:
    double stripStart_;
    bool hasTriangulation_;
};

// A height field with a narrow spike at u=0, much narrower than a coarse
// tessellation's grid spacing -- mirrors the cylinder's curved lateral
// surface, where a fixed low-resolution tessellation misses fine mesh-scale
// features once refinement shrinks elements below the tessellation's own
// cell size (see RCDTMesherCylinderTest.AllEdgeNodesCovered's iteration-cap
// regression this fixes).
class MockSpikeSurface : public Geometry3D::ISurface3D
{
public:
    // spikeCenter deliberately off both the domain's corners and its exact
    // midpoint -- the spike's own peak has zero slope by symmetry, so a
    // flatness probe that happened to land exactly there would see the same
    // normal as the flat far-field and misjudge the surface as planar.
    MockSpikeSurface(double halfRange, double amplitude, double spikeWidth, double spikeCenter) :
        halfRange_(halfRange),
        amplitude_(amplitude),
        spikeWidth_(spikeWidth),
        spikeCenter_(spikeCenter)
    {
    }

    Point3D getPoint(double u, double v) const override
    {
        const double normalizedU = (u - spikeCenter_) / spikeWidth_;
        return Point3D(u, v, amplitude_ * std::exp(-normalizedU * normalizedU));
    }

    Geometry3D::SurfaceDerivatives getFirstDerivatives(double u, double v) const override
    {
        auto point = getPoint(u, v);
        auto derivative = point.z() * (-2.0 * (u - spikeCenter_) / (spikeWidth_ * spikeWidth_));
        return {point, {1.0, 0.0, derivative}, {0.0, 1.0, 0.0}};
    }

    // Analytic normal of the height field z = f(u): tangents are
    // dS/du = (1, 0, f'(u)) and dS/dv = (0, 1, 0), so their cross product is
    // (-f'(u), 0, 1), normalized.
    std::optional<Vector3D> getNormal(double u, double /*v*/) const override
    {
        const double offset = u - spikeCenter_;
        const double normalizedU = offset / spikeWidth_;
        const double height = amplitude_ * std::exp(-normalizedU * normalizedU);
        const double derivative = height * (-2.0 * offset / (spikeWidth_ * spikeWidth_));
        const Point3D normal = Point3D(-derivative, 0.0, 1.0).normalized();
        return Vector3D(normal.x(), normal.y(), normal.z());
    }

    Common::BoundingBox2D getParameterBounds() const override
    {
        return Common::BoundingBox2D(-halfRange_, halfRange_, 0.0, 1.0);
    }

    std::optional<double> getGap(const Point3D& /*point*/) const override { return 0.0; }

    std::optional<Point2D> projectPointToUnderlyingSurface(const Point3D& point) const override
    {
        return Point2D(point.x(), point.y());
    }

    std::optional<Point2D> projectPointToUnderlyingSurface(const Point3D& point,
                                                           const Point2D& /*seedUV*/) const override
    {
        return projectPointToUnderlyingSurface(point);
    }

    std::string getId() const override { return "spike"; }

private:
    double halfRange_;
    double amplitude_;
    double spikeWidth_;
    double spikeCenter_;
};

// A full cylinder band around the z axis, u in [0, 2 pi] and v in [0, height]. Its four parameter
// corners collapse onto two points a height apart, so a corner-based size estimate sees only the
// height -- mirrors Flanged_Housing's face_57 (OPE-254).
class MockCylinderBand : public Geometry3D::ISurface3D
{
public:
    MockCylinderBand(double radius, double height) :
        radius_(radius),
        height_(height)
    {
    }

    Point3D getPoint(double u, double v) const override
    {
        return Point3D(radius_ * std::cos(u), radius_ * std::sin(u), v);
    }

    Geometry3D::SurfaceDerivatives getFirstDerivatives(double u, double v) const override
    {
        return {getPoint(u, v), {-radius_ * std::sin(u), radius_ * std::cos(u), 0.0}, {0.0, 0.0, 1.0}};
    }

    std::optional<Vector3D> getNormal(double u, double /*v*/) const override
    {
        return Vector3D(std::cos(u), std::sin(u), 0.0);
    }

    Common::BoundingBox2D getParameterBounds() const override
    {
        return Common::BoundingBox2D(0.0, 2.0 * M_PI, 0.0, height_);
    }

    std::optional<double> getGap(const Point3D& point) const override
    {
        return std::abs(std::hypot(point.x(), point.y()) - radius_);
    }

    std::optional<Point2D> projectPointToUnderlyingSurface(const Point3D& point) const override
    {
        auto u = std::atan2(point.y(), point.x());
        return Point2D(u < 0.0 ? u + 2.0 * M_PI : u, point.z());
    }

    std::optional<Point2D> projectPointToUnderlyingSurface(const Point3D& point,
                                                           const Point2D& /*seedUV*/) const override
    {
        return projectPointToUnderlyingSurface(point);
    }

    std::string getId() const override { return "cylinderBand"; }

private:
    double radius_;
    double height_;
};

} // namespace

// ============================================================================
// build() + findCrossingNearest()
// ============================================================================

namespace
{
// Whether segment (a, b) crosses the tessellation, asked the way the mesher
// asks it: through findCrossingNearest, whose cells-along-the-segment walk is
// the coverage these tests are about.
bool crosses(const SurfaceTessellation& tessellation, const Point3D& a, const Point3D& b)
{
    return tessellation.findCrossingNearest(a, b, a).has_value();
}
} // namespace

TEST(SurfaceTessellationTest, Crosses_StraddlingSegment_ReturnsTrue)
{
    const MockPlanarSurface surface(10.0);
    SurfaceTessellation tessellation;
    tessellation.build(surface, 1.0);

    EXPECT_TRUE(crosses(tessellation, Point3D(5.3, 4.7, -1.0), Point3D(5.3, 4.7, 1.0)));
}

// On a plane parameterized by (x, y), linear interpolation across the crossed
// triangle is exact, so the crossing's parameters are its own x and y: the
// seed findSurfaceCrossing() needs.
TEST(SurfaceTessellationTest, FindCrossingNearest_ReportsSurfaceParametersOfCrossing)
{
    const MockPlanarSurface surface(10.0);
    SurfaceTessellation tessellation;
    tessellation.build(surface, 1.0);

    const auto crossing = tessellation.findCrossingNearest(Point3D(5.3, 4.7, -1.0), Point3D(5.3, 4.7, 1.0),
                                                           Point3D(5.3, 4.7, -1.0));

    ASSERT_TRUE(crossing.has_value());
    EXPECT_NEAR(crossing->uv.x(), 5.3, 1e-12);
    EXPECT_NEAR(crossing->uv.y(), 4.7, 1e-12);
}

TEST(SurfaceTessellationTest, Crosses_BothEndpointsSameSide_ReturnsFalse)
{
    const MockPlanarSurface surface(10.0);
    SurfaceTessellation tessellation;
    tessellation.build(surface, 1.0);

    EXPECT_FALSE(crosses(tessellation, Point3D(5.3, 4.7, 1.0), Point3D(5.3, 4.7, 2.0)));
}

// A crossing just inside each side of the patch -- where a crease with the
// neighbouring surface sits -- must be found. The jittered grid used to start
// a fraction of a cell inside the minimum edge, leaving a band there that no
// triangle covered; on the dense saddle every missed crease crossing lay in
// it (OPE-186).
TEST(SurfaceTessellationTest, Crosses_JustInsideEachSide_ReturnsTrue)
{
    const MockPlanarSurface surface(10.0);
    SurfaceTessellation tessellation;
    tessellation.build(surface, 1.0);

    for (const auto& [x, y] : {std::pair{0.05, 4.7}, std::pair{9.95, 4.7}, std::pair{5.3, 0.05}, std::pair{5.3, 9.95}})
        EXPECT_TRUE(crosses(tessellation, Point3D(x, y, -1.0), Point3D(x, y, 1.0))) << x << ", " << y;
}

TEST(SurfaceTessellationTest, Crosses_OutsideParameterBounds_ReturnsFalse)
{
    // Crosses z=0, but at (x,y) = (20,20) -- outside the surface's own
    // [0,10]x[0,10] footprint, so no tessellation triangle should cover it.
    const MockPlanarSurface surface(10.0);
    SurfaceTessellation tessellation;
    tessellation.build(surface, 1.0);

    EXPECT_FALSE(crosses(tessellation, Point3D(20.0, 20.0, -1.0), Point3D(20.0, 20.0, 1.0)));
}

TEST(SurfaceTessellationTest, Crosses_ExtremelyLongSegment_StillDetectsCrossing)
{
    // Mirrors a dual edge whose endpoint is the orthocentre of a nearly flat
    // tetrahedron, hundreds of units away (OPE-169) -- the crossing must
    // still be found.
    const MockPlanarSurface surface(10.0);
    SurfaceTessellation tessellation;
    tessellation.build(surface, 1.0);

    EXPECT_TRUE(crosses(tessellation, Point3D(5.3, 4.7, -1.0), Point3D(5.3, 4.7, 1000.0)));
}

TEST(SurfaceTessellationTest, Build_ZeroTargetCellSize_ProducesNoTriangles)
{
    const MockPlanarSurface surface(10.0);
    SurfaceTessellation tessellation;
    tessellation.build(surface, 0.0);

    EXPECT_FALSE(crosses(tessellation, Point3D(5.3, 4.7, -1.0), Point3D(5.3, 4.7, 1.0)));
}

// ============================================================================
// Trimmed boundary (hole) handling -- the bug this class exists to fix
// ============================================================================

TEST(SurfaceTessellationTest, Crosses_ThroughHole_ReturnsFalse)
{
    // A segment crossing z=0 at the exact center of a hole cut into the
    // surface must not be classified as crossing the surface there --
    // there's no real material for it to be crossing.
    const MockPlanarSurfaceWithHole surface(10.0, /*holeRadius=*/2.0);
    SurfaceTessellation tessellation;
    tessellation.build(surface, 0.5);

    EXPECT_FALSE(crosses(tessellation, Point3D(5.3, 4.7, -1.0), Point3D(5.3, 4.7, 1.0)));
}

TEST(SurfaceTessellationTest, Crosses_AwayFromHole_ReturnsTrue)
{
    const MockPlanarSurfaceWithHole surface(10.0, /*holeRadius=*/2.0);
    SurfaceTessellation tessellation;
    tessellation.build(surface, 0.5);

    EXPECT_TRUE(crosses(tessellation, Point3D(1.3, 0.7, -1.0), Point3D(1.3, 0.7, 1.0)));
}

// ============================================================================
// Resolution scaling for curved surfaces
// ============================================================================

namespace
{
// Off both the domain's corners (+-5) and its exact midpoint (0) -- see
// MockSpikeSurface's constructor doc.
constexpr double SPIKE_CENTER = 1.7;
} // namespace

TEST(SurfaceTessellationTest, Crosses_CoarseTargetCellSizeMissesNarrowSpike)
{
    // targetCellSize = 5.0 on a 10-unit wide surface gives ~3 samples per
    // direction. The spike (width 0.1) is far narrower than the grid spacing,
    // so no sample column lands near it and the tessellation looks flat.
    const MockSpikeSurface surface(/*halfRange=*/5.0, /*amplitude=*/10.0, /*spikeWidth=*/0.1, SPIKE_CENTER);
    SurfaceTessellation tessellation;
    tessellation.build(surface, 5.0);

    // The true surface reaches z=10 at the spike center; a segment spanning
    // z=[8,12] there crosses the true surface but not this coarse oracle.
    EXPECT_FALSE(crosses(tessellation, Point3D(SPIKE_CENTER, 0.5, 8.0), Point3D(SPIKE_CENTER, 0.5, 12.0)));
}

TEST(SurfaceTessellationTest, Crosses_FineTargetCellSizeFindsNarrowSpike)
{
    // targetCellSize = 0.02 on a 10-unit wide surface gives ~400 samples per
    // direction (the cap). Spacing of 0.025 per column guarantees a column
    // lands within the spike's 0.1-unit width at position SPIKE_CENTER.
    const MockSpikeSurface surface(/*halfRange=*/5.0, /*amplitude=*/10.0, /*spikeWidth=*/0.1, SPIKE_CENTER);
    SurfaceTessellation tessellation;
    tessellation.build(surface, 0.02);

    EXPECT_TRUE(crosses(tessellation, Point3D(SPIKE_CENTER, 0.5, 8.0), Point3D(SPIKE_CENTER, 0.5, 12.0)));
}

// The band's corners give a diameter of its height, 1.44, which samples a circumference of 628 with
// 11 columns: an 11-sided prism whose faces sit up to 4 inside the true surface. Sampled for its
// circumference instead, the cap of 400 columns leaves a sag of about 0.003.
TEST(SurfaceTessellationTest, ClosedBandIsSampledForItsCircumference)
{
    constexpr double RADIUS = 100.0;
    const MockCylinderBand surface(RADIUS, /*height=*/1.44);
    SurfaceTessellation tessellation;
    tessellation.build(surface, 0.141);

    constexpr int ANGLE_COUNT = 8;
    for (int angleIndex = 0; angleIndex < ANGLE_COUNT; ++angleIndex)
    {
        auto angle = 2.0 * M_PI * angleIndex / ANGLE_COUNT;
        Point3D direction(std::cos(angle), std::sin(angle), 0.0);
        Point3D inner = 99.0 * direction + Point3D(0.0, 0.0, 0.72);
        Point3D outer = 101.0 * direction + Point3D(0.0, 0.0, 0.72);

        auto crossing = tessellation.findCrossingNearest(inner, outer, inner);

        ASSERT_TRUE(crossing.has_value()) << "angle " << angle;
        EXPECT_NEAR(std::hypot(crossing->point.x(), crossing->point.y()), RADIUS, 0.01) << "angle " << angle;
    }
}

// A cell of 5 on a 10-wide plane leaves the 0.02 strip between grid columns: the grid alone has no
// triangle there, and the surface's own triangulation is what covers it.
TEST(SurfaceTessellationTest, Crosses_TrimFollowingTriangulationFindsStripNarrowerThanCell)
{
    constexpr double STRIP_START = 4.31;
    Point3D below(STRIP_START + 0.01, 3.3, -1.0);
    Point3D above(STRIP_START + 0.01, 3.3, 1.0);

    SurfaceTessellation gridOnly;
    gridOnly.build(MockStripSurface(10.0, STRIP_START, /*hasTriangulation=*/false), 5.0);
    EXPECT_FALSE(crosses(gridOnly, below, above));

    SurfaceTessellation withTriangulation;
    withTriangulation.build(MockStripSurface(10.0, STRIP_START, /*hasTriangulation=*/true), 5.0);
    auto crossing = withTriangulation.findCrossingNearest(below, above, below);

    ASSERT_TRUE(crossing.has_value());
    EXPECT_NEAR(crossing->uv.x(), STRIP_START + 0.01, 1e-12);
    EXPECT_NEAR(crossing->uv.y(), 3.3, 1e-12);
}
