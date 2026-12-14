#include <gtest/gtest.h>

#include "Geometry/3D/OpenCascade/OpenCascadeSurface.h"

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRep_Tool.hxx>
#include <Poly_Triangulation.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Wire.hxx>
#include <cmath>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Circ.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Pln.hxx>
#include <gp_Sphere.hxx>
#include <numbers>

namespace
{

constexpr double TOLERANCE = 1e-9;

TopoDS_Face makePlanarFace()
{
    return BRepBuilderAPI_MakeFace(gp_Pln(gp_Ax3()), -1.0, 1.0, -1.0, 1.0).Face();
}

TopoDS_Face makeCylindricalFace(double radius)
{
    return BRepBuilderAPI_MakeFace(gp_Cylinder(gp_Ax3(), radius),
                                   0.0,
                                   2.0 * std::numbers::pi,
                                   0.0,
                                   1.0)
        .Face();
}

TopoDS_Face makeSphericalFace(double radius)
{
    return BRepBuilderAPI_MakeFace(gp_Sphere(gp_Ax3(), radius),
                                   0.0,
                                   2.0 * std::numbers::pi,
                                   -std::numbers::pi / 2.0,
                                   std::numbers::pi / 2.0)
        .Face();
}

// The plane z = 0 trimmed to the ring between two circles about the origin.
TopoDS_Face makeAnnulusFace(double innerRadius, double outerRadius)
{
    auto circleWire = [](double radius)
    { return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(), radius)).Edge()).Wire(); };

    BRepBuilderAPI_MakeFace faceMaker(gp_Pln(gp_Ax3()), circleWire(outerRadius));
    faceMaker.Add(TopoDS::Wire(circleWire(innerRadius).Reversed()));
    return faceMaker.Face();
}

double triangleArea(const Geometry3D::SurfaceTriangulation& triangulation, const std::array<size_t, 3>& triangle)
{
    auto& points = triangulation.points;
    return 0.5 * (points[triangle[1]] - points[triangle[0]]).cross(points[triangle[2]] - points[triangle[0]]).norm();
}

} // namespace

TEST(OpenCascadeSurfaceCurvatureTest, PlaneHasZeroCurvatureInBothDirections)
{
    Geometry3D::OpenCascadeSurface surface(makePlanarFace());

    const auto curvatures = surface.getPrincipalCurvatures(0.25, -0.5);

    ASSERT_TRUE(curvatures.has_value());
    EXPECT_NEAR(curvatures->minimum, 0.0, TOLERANCE);
    EXPECT_NEAR(curvatures->maximum, 0.0, TOLERANCE);
}

TEST(OpenCascadeSurfaceCurvatureTest, CylinderIsFlatAlongItsAxisAndCurvedAround)
{
    constexpr double RADIUS = 2.5;
    Geometry3D::OpenCascadeSurface surface(makeCylindricalFace(RADIUS));

    const auto curvatures = surface.getPrincipalCurvatures(1.0, 0.5);

    ASSERT_TRUE(curvatures.has_value());
    // One principal direction runs along the axis (straight), the other
    // around the circumference (radius of curvature = the cylinder radius).
    EXPECT_NEAR(curvatures->minimum, -1.0 / RADIUS, TOLERANCE);
    EXPECT_NEAR(curvatures->maximum, 0.0, TOLERANCE);
}

TEST(OpenCascadeSurfaceCurvatureTest, SphereCurvesEquallyInEveryDirection)
{
    constexpr double RADIUS = 4.0;
    Geometry3D::OpenCascadeSurface surface(makeSphericalFace(RADIUS));

    const auto curvatures = surface.getPrincipalCurvatures(1.0, 0.0);

    ASSERT_TRUE(curvatures.has_value());
    EXPECT_NEAR(curvatures->minimum, -1.0 / RADIUS, TOLERANCE);
    EXPECT_NEAR(curvatures->maximum, -1.0 / RADIUS, TOLERANCE);
}

TEST(OpenCascadeSurfaceCurvatureTest, ReversedFaceNegatesCurvatureAlongWithItsNormal)
{
    constexpr double RADIUS = 2.5;
    const TopoDS_Face face = makeCylindricalFace(RADIUS);

    Geometry3D::OpenCascadeSurface forward(face);
    Geometry3D::OpenCascadeSurface reversed(TopoDS::Face(face.Reversed()));

    const auto forwardCurvatures = forward.getPrincipalCurvatures(1.0, 0.5);
    const auto reversedCurvatures = reversed.getPrincipalCurvatures(1.0, 0.5);

    ASSERT_TRUE(forwardCurvatures.has_value());
    ASSERT_TRUE(reversedCurvatures.has_value());

    // Curvature is signed against getNormal(), so reversing the face must
    // flip both values -- and swap which one is the minimum.
    EXPECT_NEAR(reversedCurvatures->minimum, -forwardCurvatures->maximum, TOLERANCE);
    EXPECT_NEAR(reversedCurvatures->maximum, -forwardCurvatures->minimum, TOLERANCE);
    EXPECT_LE(reversedCurvatures->minimum, reversedCurvatures->maximum);

    const auto forwardNormal = forward.getNormal(1.0, 0.5);
    const auto reversedNormal = reversed.getNormal(1.0, 0.5);
    ASSERT_TRUE(forwardNormal.has_value());
    ASSERT_TRUE(reversedNormal.has_value());
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        EXPECT_NEAR((*reversedNormal)[axis], -(*forwardNormal)[axis], TOLERANCE);
    }
}

TEST(OpenCascadeSurfaceTriangulationTest, CylinderNodesLieOnSurfaceAndMatchTheirParameters)
{
    constexpr double RADIUS = 2.5;
    constexpr double DEFLECTION = 0.01;
    Geometry3D::OpenCascadeSurface surface(makeCylindricalFace(RADIUS));

    auto triangulation = surface.triangulateTrimmedPatch(DEFLECTION);

    ASSERT_TRUE(triangulation.has_value());
    ASSERT_FALSE(triangulation->triangles.empty());
    ASSERT_EQ(triangulation->parameters.size(), triangulation->points.size());
    for (size_t node = 0; node < triangulation->points.size(); ++node)
    {
        auto& parameters = triangulation->parameters[node];
        EXPECT_LT((surface.getPoint(parameters.x(), parameters.y()) - triangulation->points[node]).norm(),
                  TOLERANCE * RADIUS);
    }
    for (auto& triangle : triangulation->triangles)
    {
        Meshing::Point3D centroid = (triangulation->points[triangle[0]] + triangulation->points[triangle[1]] +
                                     triangulation->points[triangle[2]]) /
                                    3.0;
        auto gap = surface.getGap(centroid);
        ASSERT_TRUE(gap.has_value());
        EXPECT_LE(*gap, DEFLECTION + TOLERANCE);
    }
}

TEST(OpenCascadeSurfaceTriangulationTest, AnnulusTrianglesStayInsideTrim)
{
    constexpr double INNER_RADIUS = 1.0;
    constexpr double OUTER_RADIUS = 2.0;
    Geometry3D::OpenCascadeSurface surface(makeAnnulusFace(INNER_RADIUS, OUTER_RADIUS));

    auto triangulation = surface.triangulateTrimmedPatch(0.001);

    ASSERT_TRUE(triangulation.has_value());
    double area = 0.0;
    for (auto& triangle : triangulation->triangles)
    {
        Meshing::Point2D centroid = (triangulation->parameters[triangle[0]] + triangulation->parameters[triangle[1]] +
                                     triangulation->parameters[triangle[2]]) /
                                    3.0;
        EXPECT_TRUE(surface.isUVWithinTrimmedBoundary(centroid.x(), centroid.y()));
        area += triangleArea(*triangulation, triangle);
    }
    auto annulusArea = std::numbers::pi * (OUTER_RADIUS * OUTER_RADIUS - INNER_RADIUS * INNER_RADIUS);
    EXPECT_NEAR(area, annulusArea, 0.01 * annulusArea);
}

TEST(OpenCascadeSurfaceTriangulationTest, LeavesTheFaceUntriangulated)
{
    auto face = makeCylindricalFace(2.5);
    Geometry3D::OpenCascadeSurface surface(face);

    ASSERT_TRUE(surface.triangulateTrimmedPatch(0.01).has_value());

    TopLoc_Location location;
    EXPECT_TRUE(BRep_Tool::Triangulation(face, location).IsNull());
}
