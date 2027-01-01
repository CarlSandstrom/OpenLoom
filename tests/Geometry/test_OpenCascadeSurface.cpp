#include <gtest/gtest.h>

#include "Geometry/3D/OpenCascade/OpenCascadeSurface.h"
#include "TrimmedShapes.h"

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_Curve.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_Plane.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <algorithm>
#include <array>
#include <cmath>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Circ.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Sphere.hxx>
#include <numbers>
#include <vector>

namespace
{

constexpr double TOLERANCE = 1e-9;
constexpr double FULL_TURN = 2.0 * std::numbers::pi;

TopoDS_Face makePlanarFace()
{
    return BRepBuilderAPI_MakeFace(gp_Pln(gp_Ax3()), -1.0, 1.0, -1.0, 1.0).Face();
}

TopoDS_Face makeCylindricalFace(double radius, double uMax = FULL_TURN)
{
    return BRepBuilderAPI_MakeFace(gp_Cylinder(gp_Ax3(), radius),
                                   0.0,
                                   uMax,
                                   0.0,
                                   1.0)
        .Face();
}

TopoDS_Face makeSphericalFace(double radius)
{
    return BRepBuilderAPI_MakeFace(gp_Sphere(gp_Ax3(), radius),
                                   0.0,
                                   FULL_TURN,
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

// A wire of one edge, which follows the spline over the given range. Its ends need not meet.
TopoDS_Wire makeSplineWire(const Handle(Geom_Surface)& surface, const Handle(Geom2d_BSplineCurve)& spline,
                           double firstParameter, double lastParameter)
{
    // BRepBuilderAPI_MakeEdge would shift the range into the first period, so it gets a placeholder.
    TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(spline, surface, 0.25, 0.75);
    TopoDS_Wire wire;
    BRep_Builder builder;
    builder.Range(edge, firstParameter, lastParameter);
    builder.MakeWire(wire);
    builder.Add(wire, edge);
    return wire;
}

// A face of the surface whose only edge follows the spline over the given range.
TopoDS_Face makeFaceWithSplineEdge(const Handle(Geom_Surface)& surface, const Handle(Geom2d_BSplineCurve)& spline,
                                   double firstParameter, double lastParameter)
{
    TopoDS_Face face;
    BRep_Builder builder;
    builder.MakeFace(face, surface, Precision::Confusion());
    builder.Add(face, makeSplineWire(surface, spline, firstParameter, lastParameter));
    return face;
}

bool contains(const Common::BoundingBox2D& box, const gp_Pnt2d& point)
{
    return point.X() >= box.getUMin() - TOLERANCE && point.X() <= box.getUMax() + TOLERANCE &&
           point.Y() >= box.getVMin() - TOLERANCE && point.Y() <= box.getVMax() + TOLERANCE;
}

// Cuts a hole beside the seam at u = 0 into the face. The hole's edge runs across the end of its
// spline's period at 1. The poles of the spline reach past the seam, but the hole does not.
void addHoleBesideSeam(TopoDS_Face& face)
{
    constexpr double CENTRE_U = 0.5;
    constexpr double POLE_RADIUS_U = 0.52;
    auto spline = TestSupport::makePeriodicSpline(gp_Pnt2d(CENTRE_U, 0.5), POLE_RADIUS_U, 0.3);
    BRep_Builder().Add(face, makeSplineWire(BRep_Tool::Surface(face), spline, 0.9, 1.9));
}

// Points along every trim curve of the face, in its parameter plane.
std::vector<gp_Pnt2d> sampleTrimCurves(const TopoDS_Face& face)
{
    constexpr int SAMPLES_PER_CURVE = 1000;
    std::vector<gp_Pnt2d> points;
    for (TopExp_Explorer explorer(face, TopAbs_EDGE); explorer.More(); explorer.Next())
    {
        double first = 0.0;
        double last = 0.0;
        auto curve = BRep_Tool::CurveOnSurface(TopoDS::Edge(explorer.Current()), face, first, last);
        for (int sample = 0; sample <= SAMPLES_PER_CURVE; ++sample)
        {
            points.push_back(curve->Value(first + (last - first) * sample / SAMPLES_PER_CURVE));
        }
    }
    return points;
}

// Every trim curve of the face lies inside the boxes, and no box is too large in both directions.
void expectBoundsCoverTrimCurves(const TopoDS_Face& face, double maximumUExtent, double maximumVExtent)
{
    auto bounds = Geometry3D::OpenCascadeSurface(face).getTrimCurveBounds(maximumUExtent, maximumVExtent);
    ASSERT_TRUE(bounds.has_value());
    for (auto& box : *bounds)
    {
        EXPECT_TRUE(box.getUMax() - box.getUMin() <= maximumUExtent ||
                    box.getVMax() - box.getVMin() <= maximumVExtent);
    }

    auto points = sampleTrimCurves(face);
    EXPECT_FALSE(points.empty());
    for (auto& point : points)
    {
        EXPECT_TRUE(std::any_of(bounds->begin(), bounds->end(),
                                [&point](const Common::BoundingBox2D& box) { return contains(box, point); }))
            << "at (" << point.X() << ", " << point.Y() << ")";
    }
}

void expectParameterBoundsCoverTrimCurves(const TopoDS_Face& face)
{
    auto bounds = Geometry3D::OpenCascadeSurface(face).getParameterBounds();
    auto points = sampleTrimCurves(face);
    EXPECT_FALSE(points.empty());
    for (auto& point : points)
    {
        EXPECT_TRUE(contains(bounds, point)) << "at (" << point.X() << ", " << point.Y() << ")";
    }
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

TEST(OpenCascadeSurfaceTrimmedBoundaryTest, AnswerRepeatsEveryPeriod)
{
    Geometry3D::OpenCascadeSurface surface(makeCylindricalFace(1.0, std::numbers::pi));
    for (auto shift : {-FULL_TURN, 0.0, FULL_TURN})
    {
        EXPECT_TRUE(surface.isUVWithinTrimmedBoundary(1.0 + shift, 0.5)) << "shifted by " << shift;
        EXPECT_FALSE(surface.isUVWithinTrimmedBoundary(4.0 + shift, 0.5)) << "shifted by " << shift;
    }
}

TEST(OpenCascadeSurfaceParameterBoundsTest, CoverTheTrimCurves)
{
    for (TopExp_Explorer explorer(TestSupport::makeBoxWithHole(), TopAbs_FACE); explorer.More(); explorer.Next())
    {
        expectParameterBoundsCoverTrimCurves(TopoDS::Face(explorer.Current()));
    }
    expectParameterBoundsCoverTrimCurves(makeCylindricalFace(2.5));
    expectParameterBoundsCoverTrimCurves(TestSupport::makeFaceInsidePeriodicSpline());
}

// OpenCASCADE cuts these ranges down to the point where they touch the first period.
TEST(OpenCascadeSurfaceParameterBoundsTest, CoverATrimCurveOutsideTheFirstPeriod)
{
    Handle(Geom_Surface) plane = new Geom_Plane(gp_Ax3());
    auto spline = TestSupport::makePeriodicSpline(gp_Pnt2d(0.0, 0.0), 6.0, 4.0);

    expectParameterBoundsCoverTrimCurves(makeFaceWithSplineEdge(plane, spline, 1.0, 1.4));
    expectParameterBoundsCoverTrimCurves(makeFaceWithSplineEdge(plane, spline, -0.3, 0.0));
}

TEST(OpenCascadeSurfaceParameterBoundsTest, IgnoreARoundingErrorPastThePeriod)
{
    Handle(Geom_Surface) plane = new Geom_Plane(gp_Ax3());
    auto spline = TestSupport::makePeriodicSpline(gp_Pnt2d(0.0, 0.0), 6.0, 4.0);

    auto exact = Geometry3D::OpenCascadeSurface(makeFaceWithSplineEdge(plane, spline, 0.6, 1.0)).getParameterBounds();
    auto rounded =
        Geometry3D::OpenCascadeSurface(makeFaceWithSplineEdge(plane, spline, 0.6, 1.0 + 1e-12)).getParameterBounds();

    EXPECT_NEAR(rounded.getUMin(), exact.getUMin(), TOLERANCE);
    EXPECT_NEAR(rounded.getUMax(), exact.getUMax(), TOLERANCE);
    EXPECT_NEAR(rounded.getVMin(), exact.getVMin(), TOLERANCE);
    EXPECT_NEAR(rounded.getVMax(), exact.getVMax(), TOLERANCE);
}

// The spline stays inside the patch, but its poles do not.
TEST(OpenCascadeSurfaceParameterBoundsTest, StayInsideTheDomainOfABezierPatch)
{
    TColgp_Array2OfPnt poles(1, 2, 1, 2);
    poles.SetValue(1, 1, gp_Pnt(0.0, 0.0, 0.0));
    poles.SetValue(1, 2, gp_Pnt(0.0, 1.0, 0.0));
    poles.SetValue(2, 1, gp_Pnt(1.0, 0.0, 0.0));
    poles.SetValue(2, 2, gp_Pnt(1.0, 1.0, 1.0));
    Handle(Geom_Surface) patch = new Geom_BezierSurface(poles);
    constexpr double POLE_RADIUS = 0.54; // the spline itself comes no further than 0.49 from its centre
    auto spline = TestSupport::makePeriodicSpline(gp_Pnt2d(0.5, 0.5), POLE_RADIUS, POLE_RADIUS);
    auto face = makeFaceWithSplineEdge(patch, spline, 0.7, 1.7);

    auto bounds = Geometry3D::OpenCascadeSurface(face).getParameterBounds();

    expectParameterBoundsCoverTrimCurves(face);
    EXPECT_GE(bounds.getUMin(), 0.0);
    EXPECT_LE(bounds.getUMax(), 1.0);
    EXPECT_GE(bounds.getVMin(), 0.0);
    EXPECT_LE(bounds.getVMax(), 1.0);
}

TEST(OpenCascadeSurfaceParameterBoundsTest, KeepAFullTurnWithAHoleBesideTheSeam)
{
    auto face = makeCylindricalFace(2.5);
    addHoleBesideSeam(face);

    auto bounds = Geometry3D::OpenCascadeSurface(face).getParameterBounds();

    EXPECT_NEAR(bounds.getUMin(), 0.0, TOLERANCE);
    EXPECT_NEAR(bounds.getUMax(), FULL_TURN, TOLERANCE);
}

// A turn read from a CAD file with eight digits: the face still closes, so its bounds must stay.
TEST(OpenCascadeSurfaceParameterBoundsTest, KeepANearlyFullTurnWithAHoleBesideTheSeam)
{
    constexpr double NEARLY_FULL_TURN = FULL_TURN - 7e-9;
    auto face = makeCylindricalFace(2.5, NEARLY_FULL_TURN);
    addHoleBesideSeam(face);

    auto bounds = Geometry3D::OpenCascadeSurface(face).getParameterBounds();

    EXPECT_NEAR(bounds.getUMin(), 0.0, TOLERANCE);
    EXPECT_NEAR(bounds.getUMax(), NEARLY_FULL_TURN, TOLERANCE);
}

TEST(OpenCascadeSurfaceTrimCurveBoundsTest, BoxesCoverTheTrimCurves)
{
    for (TopExp_Explorer explorer(TestSupport::makeBoxWithHole(), TopAbs_FACE); explorer.More(); explorer.Next())
    {
        expectBoundsCoverTrimCurves(TopoDS::Face(explorer.Current()), 0.05, 0.03);
    }
    expectBoundsCoverTrimCurves(makeCylindricalFace(2.5), 0.05, 0.03);
    expectBoundsCoverTrimCurves(TestSupport::makeFaceInsidePeriodicSpline(), 0.05, 0.03);
}

// OpenCASCADE closes a gap in the outline in its own way, so past the boxes' size the curves do not
// tell where the answer changes.
TEST(OpenCascadeSurfaceTrimCurveBoundsTest, UnknownWhenTheOutlineDoesNotClose)
{
    constexpr double MAXIMUM_EXTENT = 0.3;

    Geometry3D::OpenCascadeSurface open(TestSupport::makeOpenSquareFace(3.0));
    EXPECT_FALSE(open.getTrimCurveBounds(MAXIMUM_EXTENT, MAXIMUM_EXTENT).has_value());

    Geometry3D::OpenCascadeSurface nearlyClosed(TestSupport::makeOpenSquareFace(0.01));
    EXPECT_TRUE(nearlyClosed.getTrimCurveBounds(MAXIMUM_EXTENT, MAXIMUM_EXTENT).has_value());

    // Edges shorter than a box beside the opening do not hide it.
    Geometry3D::OpenCascadeSurface shortEndEdges(TestSupport::makeOpenSquareFaceWithShortEndEdges(3.0));
    EXPECT_FALSE(shortEndEdges.getTrimCurveBounds(MAXIMUM_EXTENT, MAXIMUM_EXTENT).has_value());
}

// OpenCASCADE makes no polygon of such an outline and classifies by casting a ray, which can go wrong
// far from every curve.
TEST(OpenCascadeSurfaceTrimCurveBoundsTest, UnknownWhenThePointsAreClassifiedByRay)
{
    Geometry3D::OpenCascadeSurface unconnectedSides(TestSupport::makeSquareFaceWithUnconnectedSides());
    EXPECT_FALSE(unconnectedSides.getTrimCurveBounds(0.3, 0.3).has_value());

    Geometry3D::OpenCascadeSurface slit(TestSupport::makeSquareFaceWithSlit());
    EXPECT_FALSE(slit.getTrimCurveBounds(0.3, 0.3).has_value());
}
