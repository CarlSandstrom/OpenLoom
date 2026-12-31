#include "TrimmedShapes.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepLib.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRep_Builder.hxx>
#include <GCE2d_MakeSegment.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <GeomAPI.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Plane.hxx>
#include <Precision.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColgp_Array1OfPnt2d.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <array>
#include <cmath>
#include <cstddef>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <numbers>
#include <vector>

namespace
{
std::vector<TopoDS_Edge> connectWithLines(const std::vector<gp_Pnt>& corners);
TopoDS_Face makePlanarFace(const std::vector<TopoDS_Edge>& edges);
} // namespace

namespace TestSupport
{

TopoDS_Shape makeBoxWithHole()
{
    auto box = BRepPrimAPI_MakeBox(10.0, 10.0, 4.0).Shape();
    gp_Ax2 holeAxis(gp_Pnt(5.0, 5.0, -1.0), gp_Dir(0.0, 0.0, 1.0));
    return BRepAlgoAPI_Cut(box, BRepPrimAPI_MakeCylinder(holeAxis, 2.0, 6.0).Shape()).Shape();
}

TopoDS_Face makeOpenSquareFace(double gap)
{
    return makePlanarFace(connectWithLines({{0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {10.0, 10.0, 0.0}, {0.0, 10.0, 0.0}, {0.0, gap, 0.0}}));
}

TopoDS_Face makeOpenSquareFaceWithShortEndEdges(double gap)
{
    return makePlanarFace(connectWithLines({{0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {10.0, 0.0, 0.0}, {10.0, 10.0, 0.0}, {0.0, 10.0, 0.0}, {0.0, gap + 0.1, 0.0}, {0.0, gap, 0.0}}));
}

TopoDS_Face makeSquareFaceWithUnconnectedSides()
{
    return makePlanarFace({BRepBuilderAPI_MakeEdge(gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(10.0, 0.0, 0.0)).Edge(),
                           BRepBuilderAPI_MakeEdge(gp_Pnt(10.0, 0.0, 0.0), gp_Pnt(10.0, 10.0, 0.0)).Edge(),
                           BRepBuilderAPI_MakeEdge(gp_Pnt(10.0, 10.0, 0.0), gp_Pnt(0.0, 10.0, 0.0)).Edge(),
                           BRepBuilderAPI_MakeEdge(gp_Pnt(0.0, 10.0, 0.0), gp_Pnt(0.0, 0.0, 0.0)).Edge()});
}

TopoDS_Face makeSquareFaceWithSlit()
{
    auto start = BRepBuilderAPI_MakeVertex(gp_Pnt(0.73, 1.09, 0.0)).Vertex();
    auto end = BRepBuilderAPI_MakeVertex(gp_Pnt(3.44, 5.76, 0.0)).Vertex();
    BRep_Builder builder;
    TopoDS_Wire slit;
    builder.MakeWire(slit);
    builder.Add(slit, BRepBuilderAPI_MakeEdge(start, end).Edge());
    builder.Add(slit, BRepBuilderAPI_MakeEdge(end, start).Edge());

    auto face = makeOpenSquareFace(0.0);
    builder.Add(face, slit);
    return face;
}

TopoDS_Face makeSlantedBandFace()
{
    Handle(Geom_Surface) cylinder = new Geom_CylindricalSurface(gp_Ax3(), 1.0);
    std::array<gp_Pnt2d, 4> corners = {gp_Pnt2d(3.0, 0.0), gp_Pnt2d(9.0, 0.0), gp_Pnt2d(10.5, 4.0), gp_Pnt2d(4.5, 4.0)};
    BRepBuilderAPI_MakeWire outline;
    for (size_t side = 0; side < corners.size(); ++side)
    {
        Handle(Geom2d_Curve) line = GCE2d_MakeSegment(corners[side], corners[(side + 1) % corners.size()]).Value();
        outline.Add(BRepBuilderAPI_MakeEdge(line, cylinder).Edge());
    }
    auto face = BRepBuilderAPI_MakeFace(cylinder, outline.Wire()).Face();
    BRepLib::BuildCurves3d(face);
    return face;
}

Handle(Geom2d_BSplineCurve) makePeriodicSpline(const gp_Pnt2d& centre, double uRadius, double vRadius)
{
    constexpr int POLE_COUNT = 8;
    TColgp_Array1OfPnt2d poles(1, POLE_COUNT);
    TColStd_Array1OfReal knots(1, POLE_COUNT + 1);
    TColStd_Array1OfInteger multiplicities(1, POLE_COUNT + 1);
    multiplicities.Init(1);
    for (int pole = 0; pole < POLE_COUNT; ++pole)
    {
        auto angle = 2.0 * std::numbers::pi * pole / POLE_COUNT;
        poles.SetValue(pole + 1, gp_Pnt2d(centre.X() + uRadius * std::cos(angle), centre.Y() + vRadius * std::sin(angle)));
    }
    for (int knot = 0; knot <= POLE_COUNT; ++knot)
    {
        knots.SetValue(knot + 1, static_cast<double>(knot) / POLE_COUNT);
    }
    return new Geom2d_BSplineCurve(poles, knots, multiplicities, 3, /*Periodic=*/true);
}

TopoDS_Face makeFaceInsidePeriodicSpline()
{
    auto spline = GeomAPI::To3d(makePeriodicSpline(gp_Pnt2d(0.0, 0.0), 6.0, 4.0), gp_Pln());

    constexpr double SPLIT0 = 0.2;
    constexpr double SPLIT1 = 0.7;
    auto vertex0 = BRepBuilderAPI_MakeVertex(spline->Value(SPLIT0)).Vertex();
    auto vertex1 = BRepBuilderAPI_MakeVertex(spline->Value(SPLIT1)).Vertex();
    return makePlanarFace({BRepBuilderAPI_MakeEdge(spline, vertex0, vertex1, SPLIT0, SPLIT1).Edge(),
                           BRepBuilderAPI_MakeEdge(spline, vertex1, vertex0, SPLIT1, SPLIT0 + 1.0).Edge()});
}

} // namespace TestSupport

namespace
{

// Consecutive lines share the vertex between them; the last corner is not joined to the first.
std::vector<TopoDS_Edge> connectWithLines(const std::vector<gp_Pnt>& corners)
{
    std::vector<TopoDS_Edge> edges;
    auto start = BRepBuilderAPI_MakeVertex(corners.front()).Vertex();
    for (size_t corner = 1; corner < corners.size(); ++corner)
    {
        auto end = BRepBuilderAPI_MakeVertex(corners[corner]).Vertex();
        edges.push_back(BRepBuilderAPI_MakeEdge(start, end).Edge());
        start = end;
    }
    return edges;
}

// The plane z = 0 inside the edges. BRep_Builder accepts an outline that does not close.
TopoDS_Face makePlanarFace(const std::vector<TopoDS_Edge>& edges)
{
    BRep_Builder builder;
    TopoDS_Wire outline;
    builder.MakeWire(outline);
    for (auto& edge : edges)
    {
        builder.Add(outline, edge);
    }
    TopoDS_Face face;
    builder.MakeFace(face, new Geom_Plane(gp_Pln(gp_Ax3())), Precision::Confusion());
    builder.Add(face, outline);
    return face;
}

} // namespace
