#include "Meshing/Core/3D/General/EdgeWedgeAngle.h"

#include "Common/Exceptions/MeshException.h"
#include "Geometry/3D/Base/ISurface3D.h"
#include "Geometry/3D/OpenCascade/OpenCascadeEdge.h"
#include "Geometry/3D/OpenCascade/OpenCascadeSurface.h"

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <gp_Pnt.hxx>

#include <cmath>
#include <limits>
#include <numbers>

#include <gtest/gtest.h>

using namespace Meshing;

namespace
{

constexpr double STEP_LENGTH = 0.25;
constexpr double ANGLE_TOLERANCE_DEGREES = 0.5;

// The unit square leaving the x-axis segment [0, 1] in direction
// (0, cos a, sin a), a in degrees. a = 90 is the square in z = 0.
Geometry3D::OpenCascadeSurface squareLeavingXAxis(double angleDegrees)
{
    double angle = angleDegrees * std::numbers::pi / 180.0;
    double y = std::cos(angle);
    double z = std::sin(angle);
    BRepBuilderAPI_MakePolygon polygon(gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(1.0, 0.0, 0.0), gp_Pnt(1.0, y, z),
                                       gp_Pnt(0.0, y, z), true);
    return Geometry3D::OpenCascadeSurface(BRepBuilderAPI_MakeFace(polygon.Wire()).Face());
}

Geometry3D::OpenCascadeEdge xAxisEdge()
{
    return Geometry3D::OpenCascadeEdge(BRepBuilderAPI_MakeEdge(gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(1.0, 0.0, 0.0)).Edge());
}

// The square z = 0 leaves the x-axis at 90 degrees; a second square leaving it
// at 90 + wedge degrees meets the first at the given wedge angle.
std::optional<double> measureWedge(double wedgeDegrees)
{
    auto first = squareLeavingXAxis(90.0);
    auto second = squareLeavingXAxis(90.0 + wedgeDegrees);
    return EdgeWedgeAngle::measure(xAxisEdge(), first, second, STEP_LENGTH);
}

/// A surface that can never be projected onto.
class UnprojectableSurface : public Geometry3D::ISurface3D
{
public:
    std::optional<Vector3D> getNormal(double, double) const override { return Vector3D::UnitZ(); }
    Point3D getPoint(double u, double v) const override { return {u, v, 0.0}; }
    Geometry3D::SurfaceDerivatives getFirstDerivatives(double u, double v) const override
    {
        return {getPoint(u, v), Vector3D::UnitX(), Vector3D::UnitY()};
    }
    Common::BoundingBox2D getParameterBounds() const override { return Common::BoundingBox2D(0.0, 1.0, 0.0, 1.0); }
    std::optional<double> getGap(const Point3D&) const override { return std::nullopt; }
    std::optional<Point2D> projectPointToUnderlyingSurface(const Point3D&) const override { return std::nullopt; }
    std::optional<Point2D> projectPointToUnderlyingSurface(const Point3D&, const Point2D&) const override
    {
        return std::nullopt;
    }
    std::string getId() const override { return "unprojectable"; }
};

} // namespace

TEST(EdgeWedgeAngleTest, FlatPairIs180Degrees)
{
    auto angle = measureWedge(180.0);
    ASSERT_TRUE(angle.has_value());
    EXPECT_NEAR(*angle, 180.0, ANGLE_TOLERANCE_DEGREES);
}

TEST(EdgeWedgeAngleTest, RightAngleStepIs90Degrees)
{
    auto angle = measureWedge(90.0);
    ASSERT_TRUE(angle.has_value());
    EXPECT_NEAR(*angle, 90.0, ANGLE_TOLERANCE_DEGREES);
}

// clip-4's face_17 meets its neighbours at 17.5 degrees.
TEST(EdgeWedgeAngleTest, SharpFoldIs17Point5Degrees)
{
    auto angle = measureWedge(17.5);
    ASSERT_TRUE(angle.has_value());
    EXPECT_NEAR(*angle, 17.5, ANGLE_TOLERANCE_DEGREES);
}

TEST(EdgeWedgeAngleTest, FailedProjectionGivesNullopt)
{
    auto square = squareLeavingXAxis(90.0);
    UnprojectableSurface unprojectable;
    EXPECT_FALSE(EdgeWedgeAngle::measure(xAxisEdge(), square, unprojectable, STEP_LENGTH).has_value());
}

TEST(EdgeWedgeAngleTest, ThrowsOnNonPositiveStep)
{
    auto square = squareLeavingXAxis(90.0);
    EXPECT_THROW(EdgeWedgeAngle::measure(xAxisEdge(), square, square, 0.0), OpenLoom::MeshException);
    EXPECT_THROW(EdgeWedgeAngle::measure(xAxisEdge(), square, square, std::numeric_limits<double>::infinity()),
                 OpenLoom::MeshException);
}
