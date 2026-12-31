#include "Meshing/Core/3D/General/SurfaceTessellation.h"

#include "../../Geometry/TrimmedShapes.h"
#include "Common/BoundingBox2D.h"
#include "Common/Types.h"
#include "Geometry/3D/Base/ISurface3D.h"
#include "Geometry/3D/OpenCascade/OpenCascadeSurface.h"

#include <BRepAlgoAPI_Common.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeHalfSpace.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRep_Tool.hxx>
#include <Geom2d_Curve.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <gtest/gtest.h>
#include <optional>
#include <string>
#include <utility>
#include <vector>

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

// The plane within its parameter bounds and far off it outside them, as a spline extrapolated past its
// domain can be.
class MockSurfaceStrayingPastBounds : public MockPlanarSurface
{
public:
    using MockPlanarSurface::MockPlanarSurface;

    Point3D getPoint(double u, double v) const override
    {
        constexpr double STRAY_DISTANCE = 100.0;
        auto point = MockPlanarSurface::getPoint(u, v);
        auto bounds = getParameterBounds();
        auto isWithinBounds = u >= bounds.getUMin() && u <= bounds.getUMax() && v >= bounds.getVMin() &&
                              v <= bounds.getVMax();
        if (!isWithinBounds) point.z() += STRAY_DISTANCE;
        return point;
    }
};

// A flat, fully-trimmed rectangle [0, length] x [0, width] in the z = 0 plane.
class MockPlanarRectangle : public MockPlanarSurface
{
public:
    MockPlanarRectangle(double length, double width) :
        MockPlanarSurface(length),
        width_(width)
    {
    }

    Common::BoundingBox2D getParameterBounds() const override
    {
        return Common::BoundingBox2D(0.0, MockPlanarSurface::getParameterBounds().getUMax(), 0.0, width_);
    }

private:
    double width_;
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

protected:
    double getStripStart() const { return stripStart_; }

private:
    double stripStart_;
    bool hasTriangulation_;
};

// The strip with its four sides known as trim curves, and no triangulation.
class MockStripSurfaceWithTrimCurves : public MockStripSurface
{
public:
    MockStripSurfaceWithTrimCurves(double size, double stripStart) :
        MockStripSurface(size, stripStart, /*hasTriangulation=*/false)
    {
    }

    std::optional<std::vector<Common::BoundingBox2D>> getTrimCurveBounds(double /*maximumUExtent*/,
                                                                         double /*maximumVExtent*/) const override
    {
        auto stripStart = getStripStart();
        auto stripEnd = stripStart + STRIP_WIDTH;
        auto vMax = getParameterBounds().getVMax();
        return std::vector<Common::BoundingBox2D>{{stripStart, stripStart, 0.0, vMax},
                                                  {stripEnd, stripEnd, 0.0, vMax},
                                                  {stripStart, stripEnd, 0.0, 0.0},
                                                  {stripStart, stripEnd, vMax, vMax}};
    }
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

// A cylinder band around the z axis, u in [0, turn] and v in [0, height]. The four parameter corners of
// a full one collapse onto two points a height apart, so a corner-based size estimate sees only the
// height -- mirrors Flanged_Housing's face_57 (OPE-254).
class MockCylinderBand : public Geometry3D::ISurface3D
{
public:
    MockCylinderBand(double radius, double height, double turn = 2.0 * M_PI) :
        radius_(radius),
        height_(height),
        turn_(turn)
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
        return Common::BoundingBox2D(0.0, turn_, 0.0, height_);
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
    double turn_;
};

} // namespace

// ============================================================================
// build() + findCrossings()
// ============================================================================

namespace
{
// Whether segment (a, b) crosses the tessellation, asked the way the mesher
// asks it: through findCrossings, whose cells-along-the-segment walk is
// the coverage these tests are about.
bool crosses(const SurfaceTessellation& tessellation, const Point3D& a, const Point3D& b)
{
    return !tessellation.findCrossings(a, b, a).empty();
}

std::vector<TopoDS_Face> collectFaces(const TopoDS_Shape& shape)
{
    std::vector<TopoDS_Face> faces;
    for (TopExp_Explorer explorer(shape, TopAbs_FACE); explorer.More(); explorer.Next())
    {
        faces.push_back(TopoDS::Face(explorer.Current()));
    }
    return faces;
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
TEST(SurfaceTessellationTest, FindCrossings_ReportsSurfaceParametersOfCrossing)
{
    const MockPlanarSurface surface(10.0);
    SurfaceTessellation tessellation;
    tessellation.build(surface, 1.0);

    auto crossings = tessellation.findCrossings(Point3D(5.3, 4.7, -1.0), Point3D(5.3, 4.7, 1.0),
                                                Point3D(5.3, 4.7, -1.0));

    ASSERT_EQ(crossings.size(), 1u);
    EXPECT_NEAR(crossings.front().uv.x(), 5.3, 1e-12);
    EXPECT_NEAR(crossings.front().uv.y(), 4.7, 1e-12);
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

// The grid's outermost samples lie past the parameter bounds, where the surface's own points are no
// guide to the patch.
TEST(SurfaceTessellationTest, Crosses_JustInsideEachSideOfSurfaceStrayingPastBounds_ReturnsTrue)
{
    MockSurfaceStrayingPastBounds surface(10.0);
    SurfaceTessellation tessellation;
    tessellation.build(surface, 1.0);

    for (auto& [x, y] : {std::pair{0.05, 4.7}, std::pair{9.95, 4.7}, std::pair{5.3, 0.05}, std::pair{5.3, 9.95}})
    {
        EXPECT_TRUE(crosses(tessellation, Point3D(x, y, -1.0), Point3D(x, y, 1.0))) << x << ", " << y;
    }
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
    // targetCellSize = 5.0 on a 10-unit wide surface gives only a few samples
    // in u. The spike (width 0.002) is far narrower than the grid spacing, so
    // no sample column lands near it, and than the spacing at which the
    // surface's turn is measured, so that does not add samples either.
    const MockSpikeSurface surface(/*halfRange=*/5.0, /*amplitude=*/10.0, /*spikeWidth=*/0.002, SPIKE_CENTER);
    SurfaceTessellation tessellation;
    tessellation.build(surface, 5.0);

    // The true surface reaches z=10 at the spike center; a segment spanning
    // z=[8,12] there crosses the true surface but not this coarse oracle.
    EXPECT_FALSE(crosses(tessellation, Point3D(SPIKE_CENTER, 0.5, 8.0), Point3D(SPIKE_CENTER, 0.5, 12.0)));
}

TEST(SurfaceTessellationTest, Crosses_FineTargetCellSizeFindsNarrowSpike)
{
    // targetCellSize = 0.02 on a 10-unit wide surface gives at least 500
    // samples in u, so several columns land within the spike's 0.1-unit width
    // at position SPIKE_CENTER.
    const MockSpikeSurface surface(/*halfRange=*/5.0, /*amplitude=*/10.0, /*spikeWidth=*/0.1, SPIKE_CENTER);
    SurfaceTessellation tessellation;
    tessellation.build(surface, 0.02);

    EXPECT_TRUE(crosses(tessellation, Point3D(SPIKE_CENTER, 0.5, 8.0), Point3D(SPIKE_CENTER, 0.5, 12.0)));
}

// The band's four parameter corners lie at most its height, 1.44, apart, so they say nothing about its
// circumference of 628. A grid sized by the circumference sags less than 0.0001.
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

        auto crossings = tessellation.findCrossings(inner, outer, inner);

        ASSERT_FALSE(crossings.empty()) << "angle " << angle;
        EXPECT_NEAR(std::hypot(crossings.front().point.x(), crossings.front().point.y()), RADIUS, 0.01) << "angle " << angle;
    }
}

namespace
{
// Crosses the whole wall of a cylinder band, rim to rim, with short radial segments.
void expectWallIsFound(double radius, double turn)
{
    constexpr double TARGET_CELL_SIZE = 2.0;
    constexpr double HEIGHT = 3.0;
    constexpr int ANGLE_COUNT = 72;
    constexpr int HEIGHT_COUNT = 10;
    constexpr double HALF_LENGTH_OVER_RADIUS = 0.1;

    MockCylinderBand surface(radius, HEIGHT, turn);
    SurfaceTessellation tessellation;
    tessellation.build(surface, TARGET_CELL_SIZE);

    int found = 0;
    for (int angleIndex = 0; angleIndex < ANGLE_COUNT; ++angleIndex)
    {
        for (int heightIndex = 0; heightIndex < HEIGHT_COUNT; ++heightIndex)
        {
            auto angle = turn * angleIndex / ANGLE_COUNT;
            auto height = HEIGHT * (heightIndex + 0.5) / HEIGHT_COUNT;
            auto inner = surface.getPoint(angle, height);
            auto outer = inner;
            inner.head<2>() *= 1.0 - HALF_LENGTH_OVER_RADIUS;
            outer.head<2>() *= 1.0 + HALF_LENGTH_OVER_RADIUS;
            if (crosses(tessellation, inner, outer)) ++found;
        }
    }
    EXPECT_EQ(found, ANGLE_COUNT * HEIGHT_COUNT) << "radius " << radius << ", turn " << turn;
}
} // namespace

// Circles shorter than a few cells, down to a sixth of one, still get a loop of samples around them.
TEST(SurfaceTessellationTest, Crosses_WallOfCylinderSmallerThanCell_ReturnsTrue)
{
    for (auto radius : {0.05, 0.3, 0.6, 1.0}) expectWallIsFound(radius, 2.0 * M_PI);
}

// A wall that turns far without closing needs as many samples as a closed one (OPE-302).
TEST(SurfaceTessellationTest, Crosses_OpenWallOfCylinderSmallerThanCell_ReturnsTrue)
{
    for (auto turnInDegrees : {270.0, 350.0})
    {
        for (auto radius : {0.1, 0.3, 0.6, 1.0}) expectWallIsFound(radius, turnInDegrees * M_PI / 180.0);
    }
}

// The grid's rows past a sphere's pole must neither lay a sheet above the pole nor leave a hole in it.
TEST(SurfaceTessellationTest, Crosses_AroundPoleOfSphere_OnlyWhereTheSphereIs)
{
    constexpr double RADIUS = 2.0;
    auto faces = collectFaces(BRepPrimAPI_MakeSphere(RADIUS).Shape());
    ASSERT_EQ(faces.size(), 1u);
    Geometry3D::OpenCascadeSurface surface(faces.front());

    for (auto targetCellSize : {0.5, 2.0})
    {
        SCOPED_TRACE("cell size " + std::to_string(targetCellSize));
        SurfaceTessellation tessellation;
        tessellation.build(surface, targetCellSize);

        constexpr int DIRECTION_COUNT = 36;
        for (auto heightAbovePole : {0.02, 0.05, 0.1, 0.2})
        {
            for (int index = 0; index < DIRECTION_COUNT; ++index)
            {
                auto angle = M_PI * index / DIRECTION_COUNT;
                Point3D halfSegment(RADIUS * std::cos(angle), RADIUS * std::sin(angle), 0.0);
                Point3D middle(0.0, 0.0, RADIUS + heightAbovePole);
                EXPECT_FALSE(crosses(tessellation, middle - halfSegment, middle + halfSegment))
                    << heightAbovePole << " above the pole, angle " << angle;
            }
        }

        constexpr int STEPS_FROM_AXIS = 4; // 81 points, the one on the axis included
        constexpr double STEP = 0.05;
        for (int xStep = -STEPS_FROM_AXIS; xStep <= STEPS_FROM_AXIS; ++xStep)
        {
            for (int yStep = -STEPS_FROM_AXIS; yStep <= STEPS_FROM_AXIS; ++yStep)
            {
                Point3D below(STEP * xStep, STEP * yStep, 0.5 * RADIUS);
                Point3D above(STEP * xStep, STEP * yStep, 1.5 * RADIUS);
                auto crossings = tessellation.findCrossings(below, above, above);
                ASSERT_FALSE(crossings.empty()) << below.transpose();
                EXPECT_LE(crossings.front().uv.y(), surface.getParameterBounds().getVMax()) << below.transpose();
            }
        }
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
    auto crossings = withTriangulation.findCrossings(below, above, below);

    ASSERT_FALSE(crossings.empty());
    EXPECT_NEAR(crossings.front().uv.x(), STRIP_START + 0.01, 1e-12);
    EXPECT_NEAR(crossings.front().uv.y(), 3.3, 1e-12);
}

// The cells the strip's sides pass through are kept, although no cell has a corner inside the strip.
TEST(SurfaceTessellationTest, Crosses_TrimCurvesFindStripNarrowerThanCell)
{
    constexpr double STRIP_START = 4.31;
    MockStripSurfaceWithTrimCurves surface(10.0, STRIP_START);
    SurfaceTessellation tessellation;
    tessellation.build(surface, 5.0);

    for (auto y : {0.05, 3.3, 9.95})
    {
        Point3D below(STRIP_START + 0.01, y, -1.0);
        Point3D above(STRIP_START + 0.01, y, 1.0);
        EXPECT_TRUE(crosses(tessellation, below, above)) << y;
    }
}

// ============================================================================
// Trim classification region by region
// ============================================================================

namespace
{

// Forwards every call to another surface, counts evaluations, trim questions and triangulations, and
// remembers the cell size it was asked for trim curves at. It can hide the trim curves, which makes the
// tessellation ask about every sample.
class CallCountingSurface : public Geometry3D::ISurface3D
{
public:
    CallCountingSurface(const Geometry3D::ISurface3D& surface, bool hidesTrimCurves) :
        surface_(surface),
        hidesTrimCurves_(hidesTrimCurves)
    {
    }

    size_t getTrimQuestionCount() const { return trimQuestionCount_; }
    size_t getEvaluationCount() const { return evaluationCount_; }
    size_t getTriangulationCount() const { return triangulationCount_; }
    Point2D getParameterCellSize() const { return parameterCellSize_; }

    Point3D getPoint(double u, double v) const override
    {
        ++evaluationCount_;
        return surface_.getPoint(u, v);
    }
    Geometry3D::SurfaceDerivatives getFirstDerivatives(double u, double v) const override
    {
        return surface_.getFirstDerivatives(u, v);
    }
    std::optional<Vector3D> getNormal(double u, double v) const override { return surface_.getNormal(u, v); }
    Common::BoundingBox2D getParameterBounds() const override { return surface_.getParameterBounds(); }
    std::optional<double> getGap(const Point3D& point) const override { return surface_.getGap(point); }
    std::optional<Point2D> projectPointToUnderlyingSurface(const Point3D& point) const override
    {
        return surface_.projectPointToUnderlyingSurface(point);
    }
    std::optional<Point2D> projectPointToUnderlyingSurface(const Point3D& point, const Point2D& seedUV) const override
    {
        return surface_.projectPointToUnderlyingSurface(point, seedUV);
    }
    std::string getId() const override { return surface_.getId(); }
    std::optional<Geometry3D::PrincipalCurvatures> getPrincipalCurvatures(double u, double v) const override
    {
        return surface_.getPrincipalCurvatures(u, v);
    }
    std::optional<Geometry3D::SurfaceTriangulation> triangulateTrimmedPatch(double deflection) const override
    {
        ++triangulationCount_;
        return surface_.triangulateTrimmedPatch(deflection);
    }

    bool isUVWithinTrimmedBoundary(double u, double v) const override
    {
        ++trimQuestionCount_;
        return surface_.isUVWithinTrimmedBoundary(u, v);
    }

    std::optional<std::vector<Common::BoundingBox2D>> getTrimCurveBounds(double maximumUExtent,
                                                                         double maximumVExtent) const override
    {
        parameterCellSize_ = {maximumUExtent, maximumVExtent};
        if (hidesTrimCurves_) return std::nullopt;
        return surface_.getTrimCurveBounds(maximumUExtent, maximumVExtent);
    }

private:
    const Geometry3D::ISurface3D& surface_;
    bool hidesTrimCurves_;
    mutable size_t trimQuestionCount_ = 0;
    mutable size_t evaluationCount_ = 0;
    mutable size_t triangulationCount_ = 0;
    mutable Point2D parameterCellSize_ = Point2D::Zero();
};

// A cylinder of radius 2 about the z axis, from z = 0 up to a slanted plane.
TopoDS_Shape makeSlantedCylinder()
{
    auto cylinder = BRepPrimAPI_MakeCylinder(2.0, 10.0).Shape();
    auto slantedPlane = BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(0.0, 0.0, 5.0), gp_Dir(1.0, 0.0, 2.0))).Face();
    auto below = BRepPrimAPI_MakeHalfSpace(slantedPlane, gp_Pnt(0.0, 0.0, 0.0)).Solid();
    return BRepAlgoAPI_Common(cylinder, below).Shape();
}

// Parameter points over the face's parameter rectangle and a margin around it, and points on and close
// to both sides of every trim curve.
std::vector<Point2D> collectParameterPoints(const TopoDS_Face& face, const Common::BoundingBox2D& bounds)
{
    constexpr int GRID_POINTS = 41;
    constexpr int POINTS_PER_CURVE = 25;
    constexpr double MARGIN = 0.15; // of the rectangle's extent, on each side
    auto uExtent = bounds.getUMax() - bounds.getUMin();
    auto vExtent = bounds.getVMax() - bounds.getVMin();

    std::vector<Point2D> points;
    for (int uIndex = 0; uIndex < GRID_POINTS; ++uIndex)
    {
        for (int vIndex = 0; vIndex < GRID_POINTS; ++vIndex)
        {
            points.emplace_back(bounds.getUMin() + uExtent * ((1.0 + 2.0 * MARGIN) * uIndex / (GRID_POINTS - 1) - MARGIN),
                                bounds.getVMin() + vExtent * ((1.0 + 2.0 * MARGIN) * vIndex / (GRID_POINTS - 1) - MARGIN));
        }
    }
    for (TopExp_Explorer explorer(face, TopAbs_EDGE); explorer.More(); explorer.Next())
    {
        double first = 0.0;
        double last = 0.0;
        auto curve = BRep_Tool::CurveOnSurface(TopoDS::Edge(explorer.Current()), face, first, last);
        for (int index = 0; index < POINTS_PER_CURVE; ++index)
        {
            auto onCurve = curve->Value(first + (last - first) * index / (POINTS_PER_CURVE - 1));
            for (auto offset : {-0.03, -0.003, 0.003, 0.03})
            {
                points.emplace_back(onCurve.X() + offset * uExtent, onCurve.Y() + offset * vExtent);
                points.emplace_back(onCurve.X() + offset * uExtent, onCurve.Y() - offset * vExtent);
            }
        }
    }
    return points;
}

struct ProbeCounts
{
    size_t crossings = 0;
    size_t misses = 0;
    size_t trimQuestions = 0;
    size_t trimQuestionsSampleBySample = 0; // asked when the trim curves are not known
};

// Whether some point at most two cells from uv in each direction lies within the trim.
bool isNearTrimmedPatch(const Geometry3D::ISurface3D& surface, const Point2D& uv, const Point2D& cellSize)
{
    constexpr int STEPS_PER_CELL = 4;
    constexpr int REACH = 2 * STEPS_PER_CELL;

    if (surface.isUVWithinTrimmedBoundary(uv.x(), uv.y())) return true;
    for (int uStep = -REACH; uStep <= REACH; ++uStep)
    {
        for (int vStep = -REACH; vStep <= REACH; ++vStep)
        {
            auto u = uv.x() + cellSize.x() * uStep / STEPS_PER_CELL;
            auto v = uv.y() + cellSize.y() * vStep / STEPS_PER_CELL;
            if (surface.isUVWithinTrimmedBoundary(u, v)) return true;
        }
    }
    return false;
}

// Every probe point within the trim is found, no crossing lies far from the patch, and never more
// trim questions are asked than when the trim curves are not known. They can be equally many: every sample
// of a small face can lie near a trim curve.
ProbeCounts expectCrossingsMatchTrimmedPatch(const TopoDS_Face& face, double targetCellSize)
{
    Geometry3D::OpenCascadeSurface surface(face);
    CallCountingSurface shown(surface, /*hidesTrimCurves=*/false);
    CallCountingSurface hidden(surface, /*hidesTrimCurves=*/true);
    SurfaceTessellation samplewise; // only for the number of questions it asks
    samplewise.build(hidden, targetCellSize);
    SurfaceTessellation tessellation;
    tessellation.build(shown, targetCellSize);
    EXPECT_LE(shown.getTrimQuestionCount(), hidden.getTrimQuestionCount());

    constexpr double HALF_LENGTH = 0.1;
    ProbeCounts counts;
    counts.trimQuestions = shown.getTrimQuestionCount();
    counts.trimQuestionsSampleBySample = hidden.getTrimQuestionCount();
    for (auto& parameters : collectParameterPoints(face, surface.getParameterBounds()))
    {
        auto normal = surface.getNormal(parameters.x(), parameters.y());
        if (!normal) continue; // a pole

        auto point = surface.getPoint(parameters.x(), parameters.y());
        auto crossings =
            tessellation.findCrossings(point - HALF_LENGTH * *normal, point + HALF_LENGTH * *normal, point);
        ++(crossings.empty() ? counts.misses : counts.crossings);

        if (!crossings.empty())
        {
            auto& nearestUV = crossings.front().uv;
            EXPECT_TRUE(isNearTrimmedPatch(surface, nearestUV, shown.getParameterCellSize()))
                << parameters.transpose() << " crossed at " << nearestUV.transpose();
        }
        else
        {
            EXPECT_FALSE(surface.isUVWithinTrimmedBoundary(parameters.x(), parameters.y())) << parameters.transpose();
        }
    }
    return counts;
}

} // namespace

TEST(SurfaceTessellationTest, CrossingsMatchTrimmedPatch)
{
    std::vector<TopoDS_Face> faces = {TestSupport::makeOpenSquareFace(0.01), TestSupport::makeSlantedBandFace(),
                                      TestSupport::makeFaceInsidePeriodicSpline()};
    for (auto& shape : {TestSupport::makeBoxWithHole(), BRepPrimAPI_MakeSphere(3.0).Shape(),
                        BRepPrimAPI_MakeTorus(4.0, 1.0).Shape(), makeSlantedCylinder()})
    {
        auto shapeFaces = collectFaces(shape);
        faces.insert(faces.end(), shapeFaces.begin(), shapeFaces.end());
    }
    ASSERT_EQ(faces.size(), 15u); // 3 single faces, 7 of the box, 1 sphere, 1 torus, 3 of the cylinder

    // Not per face: every parameter point of a sphere or a torus lies on it.
    size_t missCount = 0;
    size_t trimQuestionCount = 0;
    size_t trimQuestionCountSampleBySample = 0;
    for (size_t index = 0; index < faces.size(); ++index)
    {
        for (auto targetCellSize : {0.7, 0.25})
        {
            SCOPED_TRACE("face " + std::to_string(index) + ", cell size " + std::to_string(targetCellSize));
            auto counts = expectCrossingsMatchTrimmedPatch(faces[index], targetCellSize);
            EXPECT_GT(counts.crossings, 0u);
            missCount += counts.misses;
            trimQuestionCount += counts.trimQuestions;
            trimQuestionCountSampleBySample += counts.trimQuestionsSampleBySample;
        }
    }
    EXPECT_GT(missCount, 0u);
    EXPECT_LT(trimQuestionCount, trimQuestionCountSampleBySample); // some region was filled
}

TEST(SurfaceTessellationTest, TriangulationIsAskedForOnlyWhenTrimCurvesAreUnknown)
{
    MockStripSurfaceWithTrimCurves strip(10.0, 4.31);
    CallCountingSurface shown(strip, /*hidesTrimCurves=*/false);
    CallCountingSurface hidden(strip, /*hidesTrimCurves=*/true);
    SurfaceTessellation tessellation;
    tessellation.build(shown, 5.0);
    tessellation.build(hidden, 5.0);

    EXPECT_EQ(shown.getTriangulationCount(), 0u);
    EXPECT_EQ(hidden.getTriangulationCount(), 1u);
}

TEST(SurfaceTessellationTest, TrimIsAskedOnlyNearTheCurves)
{
    auto faces = collectFaces(TestSupport::makeBoxWithHole());
    constexpr int EDGES_WITH_HOLE = 5; // the four sides and the hole's circle
    auto countEdges = [](const TopoDS_Face& face)
    {
        int count = 0;
        for (TopExp_Explorer explorer(face, TopAbs_EDGE); explorer.More(); explorer.Next())
            ++count;
        return count;
    };
    auto faceWithHole = std::find_if(faces.begin(), faces.end(),
                                     [&countEdges](const TopoDS_Face& face)
                                     { return countEdges(face) == EDGES_WITH_HOLE; });
    ASSERT_NE(faceWithHole, faces.end());

    Geometry3D::OpenCascadeSurface surface(*faceWithHole);
    CallCountingSurface regionwise(surface, /*hidesTrimCurves=*/false);
    CallCountingSurface samplewise(surface, /*hidesTrimCurves=*/true);
    constexpr double TARGET_CELL_SIZE = 0.05; // the sides of 10 give 200 samples per direction
    SurfaceTessellation tessellation;
    tessellation.build(regionwise, TARGET_CELL_SIZE);
    tessellation.build(samplewise, TARGET_CELL_SIZE);

    EXPECT_GE(samplewise.getTrimQuestionCount(), 200u * 200u);
    EXPECT_LT(4 * regionwise.getTrimQuestionCount(), samplewise.getTrimQuestionCount());
}

// ============================================================================
// Sample counts
// ============================================================================

// The length's sample count used for the width too would take over 10,000 evaluations.
TEST(SurfaceTessellationTest, LongNarrowSurfaceIsSampledPerDirection)
{
    MockPlanarRectangle rectangle(100.0, 1.0);
    CallCountingSurface surface(rectangle, /*hidesTrimCurves=*/false);
    SurfaceTessellation tessellation;
    tessellation.build(surface, 1.0);

    EXPECT_LT(surface.getEvaluationCount(), 2000u);
    EXPECT_TRUE(crosses(tessellation, Point3D(50.3, 0.47, -1.0), Point3D(50.3, 0.47, 1.0)));
}

// Uncapped, the square would take 4,000,000 samples and the strip 2,000,000. Each sample past the rim
// takes two evaluations, which in the strip are half of its four columns across.
TEST(SurfaceTessellationTest, SampleCountIsCappedInTotal)
{
    MockPlanarRectangle square(2000.0, 2000.0);
    CallCountingSurface countedSquare(square, /*hidesTrimCurves=*/false);
    SurfaceTessellation tessellation;
    tessellation.build(countedSquare, 1.0);
    EXPECT_LT(countedSquare.getEvaluationCount(), 200'000u);
    EXPECT_TRUE(crosses(tessellation, Point3D(1000.3, 700.9, -1.0), Point3D(1000.3, 700.9, 1.0)));

    MockPlanarRectangle strip(1'000'000.0, 1.0);
    CallCountingSurface countedStrip(strip, /*hidesTrimCurves=*/false);
    tessellation.build(countedStrip, 1.0);
    EXPECT_LT(countedStrip.getEvaluationCount(), 500'000u);
    EXPECT_TRUE(crosses(tessellation, Point3D(500'000.3, 0.47, -1.0), Point3D(500'000.3, 0.47, 1.0)));
}
