#include "OffsetCylindersShape.h"

#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>

namespace TestSupport
{

TopoDS_Shape buildOffsetCylindersSolid()
{
    gp_Dir axisX(1.0, 0.0, 0.0);
    auto first = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), axisX),
                                          OFFSET_CYLINDERS_RADIUS,
                                          OFFSET_CYLINDERS_LENGTH)
                     .Shape();
    auto second = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(OFFSET_CYLINDERS_LENGTH, OFFSET_CYLINDERS_AXIS_OFFSET, 0.0), axisX),
                                           OFFSET_CYLINDERS_RADIUS,
                                           OFFSET_CYLINDERS_LENGTH)
                      .Shape();
    return BRepAlgoAPI_Fuse(first, second).Shape();
}

} // namespace TestSupport
