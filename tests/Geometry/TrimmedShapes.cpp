#include "TrimmedShapes.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRep_Builder.hxx>
#include <Geom_Plane.hxx>
#include <Precision.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <array>
#include <cstddef>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>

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
    std::array<TopoDS_Vertex, 5> corners = {BRepBuilderAPI_MakeVertex(gp_Pnt(0.0, 0.0, 0.0)).Vertex(),
                                            BRepBuilderAPI_MakeVertex(gp_Pnt(10.0, 0.0, 0.0)).Vertex(),
                                            BRepBuilderAPI_MakeVertex(gp_Pnt(10.0, 10.0, 0.0)).Vertex(),
                                            BRepBuilderAPI_MakeVertex(gp_Pnt(0.0, 10.0, 0.0)).Vertex(),
                                            BRepBuilderAPI_MakeVertex(gp_Pnt(0.0, gap, 0.0)).Vertex()};
    BRep_Builder builder;
    TopoDS_Wire outline;
    builder.MakeWire(outline);
    for (size_t side = 0; side + 1 < corners.size(); ++side)
    {
        builder.Add(outline, BRepBuilderAPI_MakeEdge(corners[side], corners[side + 1]).Edge());
    }

    TopoDS_Face face;
    builder.MakeFace(face, new Geom_Plane(gp_Pln(gp_Ax3())), Precision::Confusion());
    builder.Add(face, outline);
    return face;
}

} // namespace TestSupport
