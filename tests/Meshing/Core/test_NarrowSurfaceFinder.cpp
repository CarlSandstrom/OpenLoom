#include "Meshing/Core/3D/General/NarrowSurfaceFinder.h"

#include "Common/Exceptions/MeshException.h"
#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Geometry/3D/Base/ISurface3D.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"
#include "Topology/CompositeTopologyBuilder.h"
#include "Topology/Topology3D.h"

#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>

#include <cmath>
#include <numbers>
#include <string>
#include <vector>

#include <gtest/gtest.h>

using namespace Meshing;

namespace
{

constexpr double STEP_WIDTH = 0.02;
constexpr double WIDTH_THRESHOLD = 0.05;
constexpr double CYLINDER_LENGTH = 10.0;

/// Cylinders of radius 10 and 10 + STEP_WIDTH fused end to end along z: the
/// joint leaves an annular step face STEP_WIDTH wide at z = CYLINDER_LENGTH.
TopoDS_Shape steppedCylinder()
{
    gp_Dir axis(0.0, 0.0, 1.0);
    auto lower = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), axis), 10.0, CYLINDER_LENGTH).Shape();
    auto upper = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, CYLINDER_LENGTH), axis), 10.0 + STEP_WIDTH,
                                          CYLINDER_LENGTH)
                     .Shape();
    return BRepAlgoAPI_Fuse(lower, upper).Shape();
}

/// The face whose parameter-domain midpoint lies at height z.
std::string surfaceAtHeight(const Readers::TopoDS_ShapeConverter& converter, double z)
{
    for (auto& surfaceId : converter.getTopology().getAllSurfaceIds())
    {
        auto bounds = converter.getGeometryCollection().getSurface(surfaceId)->getParameterBounds();
        auto midpoint = converter.getGeometryCollection().getSurface(surfaceId)->getPoint(
            0.5 * (bounds.getUMin() + bounds.getUMax()), 0.5 * (bounds.getVMin() + bounds.getVMax()));
        if (std::abs(midpoint.z() - z) < 1e-9) return surfaceId;
    }
    return {};
}

/// A planar isosceles triangle with legs 10 long meeting at the given angle,
/// in degrees. The legs are far longer than the corner exclusion zone.
TopoDS_Shape wedgeFace(double tipAngleDegrees)
{
    constexpr double LEG_LENGTH = 10.0;
    auto halfAngle = tipAngleDegrees * std::numbers::pi / 360.0;
    gp_Pnt tip(0.0, 0.0, 0.0);
    gp_Pnt leg0(LEG_LENGTH * std::cos(halfAngle), LEG_LENGTH * std::sin(halfAngle), 0.0);
    gp_Pnt leg1(LEG_LENGTH * std::cos(halfAngle), -LEG_LENGTH * std::sin(halfAngle), 0.0);
    auto wire = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(tip, leg0), BRepBuilderAPI_MakeEdge(leg0, leg1),
                                        BRepBuilderAPI_MakeEdge(leg1, tip))
                    .Wire();
    return BRepBuilderAPI_MakeFace(wire).Face();
}

/// A planar face in z = 0 bounded by straight edges through the points, in
/// order, closing back to the first.
TopoDS_Shape planarPolygon(const std::vector<gp_Pnt>& points)
{
    BRepBuilderAPI_MakePolygon polygon;
    for (auto& point : points)
        polygon.Add(point);
    polygon.Close();
    return BRepBuilderAPI_MakeFace(polygon.Wire()).Face();
}

} // namespace

TEST(NarrowSurfaceFinderTest, FindsTheStepBetweenCoaxialCylinders)
{
    Readers::TopoDS_ShapeConverter converter(steppedCylinder());

    auto narrowSurfaces =
        NarrowSurfaceFinder::find(converter.getGeometryCollection(), converter.getTopology(), WIDTH_THRESHOLD);

    ASSERT_EQ(narrowSurfaces.size(), 1u);
    EXPECT_EQ(narrowSurfaces[0].surfaceId, surfaceAtHeight(converter, CYLINDER_LENGTH));
    EXPECT_NEAR(narrowSurfaces[0].width, STEP_WIDTH, 0.1 * STEP_WIDTH);
    EXPECT_NEAR((narrowSurfaces[0].points[1] - narrowSurfaces[0].points[0]).norm(), narrowSurfaces[0].width, 1e-12);
}

// Once merged into the side next to it, the step's inner circle is internal to
// the composite and the composite's remaining curves are far apart.
TEST(NarrowSurfaceFinderTest, MeasuresACompositeOverTheCurvesItKeeps)
{
    Readers::TopoDS_ShapeConverter converter(steppedCylinder());
    auto composite = Topology3D::CompositeTopologyBuilder::build(
        converter.getTopology(), {{"stepped_side",
                                   {surfaceAtHeight(converter, CYLINDER_LENGTH),
                                    surfaceAtHeight(converter, 1.5 * CYLINDER_LENGTH)}}});

    EXPECT_TRUE(NarrowSurfaceFinder::find(converter.getGeometryCollection(), composite, WIDTH_THRESHOLD).empty());
}

TEST(NarrowSurfaceFinderTest, BoxHasNoNarrowSurface)
{
    Readers::TopoDS_ShapeConverter converter(BRepPrimAPI_MakeBox(1.0, 1.0, 1.0).Shape());

    EXPECT_TRUE(NarrowSurfaceFinder::find(converter.getGeometryCollection(), converter.getTopology(), 0.1).empty());
}

// The seam and its twin are one curve, so the side is not measured across it.
TEST(NarrowSurfaceFinderTest, CylinderSeamIsNotMeasuredAgainstItself)
{
    Readers::TopoDS_ShapeConverter converter(BRepPrimAPI_MakeCylinder(3.0, 8.0).Shape());

    EXPECT_TRUE(NarrowSurfaceFinder::find(converter.getGeometryCollection(), converter.getTopology(), 0.1).empty());
}

// With the corner exclusion at 6 widths, only corners sharper than about 9.6
// degrees make a surface narrow.
TEST(NarrowSurfaceFinderTest, ReportsASharpWedgeButNotAModerateOne)
{
    Readers::TopoDS_ShapeConverter sharp(wedgeFace(5.0));
    Readers::TopoDS_ShapeConverter moderate(wedgeFace(30.0));

    EXPECT_EQ(NarrowSurfaceFinder::find(sharp.getGeometryCollection(), sharp.getTopology(), 0.1).size(), 1u);
    EXPECT_TRUE(NarrowSurfaceFinder::find(moderate.getGeometryCollection(), moderate.getTopology(), 0.1).empty());
}

// The chamfer is the only short edge: the two sides it joins are as close as
// it is long at their ends, but the face is 10 wide.
TEST(NarrowSurfaceFinderTest, ShortChamferDoesNotMakeAWideFaceNarrow)
{
    constexpr double CHAMFER = 0.01;
    Readers::TopoDS_ShapeConverter converter(planarPolygon(
        {gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(10.0 - CHAMFER, 0.0, 0.0), gp_Pnt(10.0, CHAMFER, 0.0), gp_Pnt(10.0, 10.0, 0.0),
         gp_Pnt(0.0, 10.0, 0.0)}));

    EXPECT_TRUE(NarrowSurfaceFinder::find(converter.getGeometryCollection(), converter.getTopology(), 0.1).empty());
}

// The short ends join the long sides, but the sides are still measured
// against each other away from the ends.
TEST(NarrowSurfaceFinderTest, LongStripWithShortEndsIsNarrow)
{
    constexpr double STRIP_WIDTH = 0.05;
    Readers::TopoDS_ShapeConverter converter(planarPolygon(
        {gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(10.0, 0.0, 0.0), gp_Pnt(10.0, STRIP_WIDTH, 0.0), gp_Pnt(0.0, STRIP_WIDTH, 0.0)}));

    auto narrowSurfaces = NarrowSurfaceFinder::find(converter.getGeometryCollection(), converter.getTopology(), 0.1);

    ASSERT_EQ(narrowSurfaces.size(), 1u);
    EXPECT_NEAR(narrowSurfaces[0].width, STRIP_WIDTH, 1e-9);
}

TEST(NarrowSurfaceFinderTest, RefusesAWidthThatIsNotPositive)
{
    Readers::TopoDS_ShapeConverter converter(BRepPrimAPI_MakeBox(1.0, 1.0, 1.0).Shape());

    EXPECT_THROW(NarrowSurfaceFinder::find(converter.getGeometryCollection(), converter.getTopology(), 0.0),
                 OpenLoom::MeshException);
}
