#include "CoincidentFaceShapes.h"

#include <BOPAlgo_Builder.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRep_Builder.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <cmath>
#include <cstddef>

namespace TestSupport
{

namespace
{

constexpr double SIZE = 10.0;

TopoDS_Shape makeCompound(const TopoDS_Shape& shape0, const TopoDS_Shape& shape1)
{
    BRep_Builder builder;
    TopoDS_Compound compound;
    builder.MakeCompound(compound);
    builder.Add(compound, shape0);
    builder.Add(compound, shape1);
    return compound;
}

} // namespace

TopoDS_Shape makeSlitBox(const std::vector<double>& slitPositions)
{
    // The outline in the plane y = 0. Each slit has two vertices at its mouth, one per side.
    std::vector<gp_Pnt> points{gp_Pnt(SIZE, 0.0, 0.0), gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(0.0, 0.0, SIZE)};
    for (auto x : slitPositions)
    {
        gp_Pnt mouth(x, 0.0, SIZE);
        points.insert(points.end(), {mouth, gp_Pnt(x, 0.0, 0.5 * SIZE), mouth});
    }
    points.emplace_back(SIZE, 0.0, SIZE);

    std::vector<TopoDS_Vertex> vertices;
    for (auto& point : points)
        vertices.push_back(BRepBuilderAPI_MakeVertex(point).Vertex());

    // BRepBuilderAPI_MakeWire would join the two vertices at a mouth.
    BRep_Builder builder;
    TopoDS_Wire outline;
    builder.MakeWire(outline);
    for (std::size_t index = 0; index < vertices.size(); ++index)
        builder.Add(outline, BRepBuilderAPI_MakeEdge(vertices[index], vertices[(index + 1) % vertices.size()]).Edge());
    outline.Closed(true);

    gp_Pln plane(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 1.0, 0.0));
    auto face = BRepBuilderAPI_MakeFace(plane, outline).Face();
    return BRepPrimAPI_MakePrism(face, gp_Vec(0.0, SIZE, 0.0)).Shape();
}

TopoDS_Shape makeBoxStandingOnLargerBox()
{
    return makeCompound(BRepPrimAPI_MakeBox(SIZE, SIZE, SIZE).Shape(),
                        BRepPrimAPI_MakeBox(gp_Pnt(3.5, 3.5, SIZE), 3.0, 3.0, 3.0).Shape());
}

TopoDS_Shape makeStackedEqualBoxes()
{
    return makeCompound(BRepPrimAPI_MakeBox(SIZE, SIZE, SIZE).Shape(),
                        BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, SIZE), SIZE, SIZE, SIZE).Shape());
}

TopoDS_Shape makeSewnStackedBoxes()
{
    constexpr double TOLERANCE = 1e-6;
    constexpr bool ALLOW_NON_MANIFOLD = true;
    // The three options between are at their defaults.
    BRepBuilderAPI_Sewing sewing(TOLERANCE, true, true, true, ALLOW_NON_MANIFOLD);
    sewing.Add(makeStackedEqualBoxes());
    sewing.Perform();
    return sewing.SewedShape();
}

TopoDS_Shape makeGluedStackedBoxes()
{
    BOPAlgo_Builder builder;
    builder.AddArgument(BRepPrimAPI_MakeBox(SIZE, SIZE, SIZE).Shape());
    builder.AddArgument(BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, SIZE), SIZE, SIZE, SIZE).Shape());
    builder.Perform();
    return builder.Shape();
}

TopoDS_Shape makeTangentWedge()
{
    constexpr double RADIUS = 2000.0;
    constexpr double LENGTH = 1.0;
    // Angle 0 is at the origin, and the arc runs towards positive x.
    gp_Circ circle(gp_Ax2(gp_Pnt(0.0, 0.0, RADIUS), gp_Dir(0.0, -1.0, 0.0), gp_Dir(0.0, 0.0, -1.0)), RADIUS);
    auto arcAngle = std::asin(LENGTH / RADIUS);
    gp_Pnt tangentPoint(0.0, 0.0, 0.0);
    gp_Pnt lineEnd(LENGTH, 0.0, 0.0);
    gp_Pnt arcEnd(LENGTH, 0.0, RADIUS * (1.0 - std::cos(arcAngle)));

    BRepBuilderAPI_MakeWire outline(BRepBuilderAPI_MakeEdge(tangentPoint, lineEnd).Edge(),
                                    BRepBuilderAPI_MakeEdge(lineEnd, arcEnd).Edge(),
                                    BRepBuilderAPI_MakeEdge(circle, tangentPoint, arcEnd).Edge());
    auto face = BRepBuilderAPI_MakeFace(outline.Wire()).Face();
    return BRepPrimAPI_MakePrism(face, gp_Vec(0.0, LENGTH, 0.0)).Shape();
}

TopoDS_Shape makeTwoFacedSheet()
{
    constexpr bool CLOSE = true;
    auto outline = BRepBuilderAPI_MakePolygon(gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(SIZE, 0.0, 0.0), gp_Pnt(SIZE, SIZE, 0.0),
                                              gp_Pnt(0.0, SIZE, 0.0), CLOSE)
                       .Wire();
    gp_Pln plane(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0));
    return makeCompound(BRepBuilderAPI_MakeFace(plane, outline).Face(),
                        BRepBuilderAPI_MakeFace(plane, outline).Face().Reversed());
}

} // namespace TestSupport
