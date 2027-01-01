#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Meshing/Core/3D/RCDT/RCDTMesher.h"
#include "Meshing/Data/3D/BoundaryDefectReport3D.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>

#include <cmath>
#include <numbers>
#include <optional>

#include <gtest/gtest.h>

using namespace Meshing;

// ============================================================================
// RCDTMesherKeyholeTest
//
// A small round wall that turns far without closing, on a plate whose other
// curves are much larger. The tessellation's cells are sized from those, so
// length alone gives the wall too few samples: it became a few flat sheets
// and lost faces (OPE-302). Each radius is one at which its wall did.
// ============================================================================

namespace
{

constexpr double PLATE_THICKNESS = 1.0;

TopoDS_Shape makeVerticalCylinder(double x, double y, double radius)
{
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, 0.0), gp_Dir(0.0, 0.0, 1.0)), radius, PLATE_THICKNESS).Shape();
}

// A round wall turning by wallTurn, with a slot out of the gap in it.
TopoDS_Shape makeKeyhole(double radius, double wallTurn)
{
    constexpr double CENTER_X = 5.13;
    constexpr double CENTER_Y = 4.87;
    auto slotLength = 4.0 * radius;
    auto halfSlotWidth = radius * std::sin(std::numbers::pi - 0.5 * wallTurn);
    TopoDS_Shape slot = BRepPrimAPI_MakeBox(gp_Pnt(CENTER_X, CENTER_Y - halfSlotWidth, 0.0),
                                            slotLength, 2.0 * halfSlotWidth, PLATE_THICKNESS)
                            .Shape();
    return BRepAlgoAPI_Fuse(makeVerticalCylinder(CENTER_X, CENTER_Y, radius), slot).Shape();
}

TopoDS_Shape makePlateWithKeyhole(double radius, double wallTurn)
{
    TopoDS_Shape plate = BRepPrimAPI_MakeBox(10.0, 10.0, PLATE_THICKNESS).Shape();
    for (auto x : {2.0, 5.0, 8.0})
    {
        for (auto y : {2.0, 8.0}) plate = BRepAlgoAPI_Cut(plate, makeVerticalCylinder(x, y, 1.0)).Shape();
    }
    return BRepAlgoAPI_Cut(plate, makeKeyhole(radius, wallTurn)).Shape();
}

void expectMeshesWithoutDefects(const TopoDS_Shape& shape)
{
    Readers::TopoDS_ShapeConverter converter(shape);
    Geometry3D::DiscretizationSettings3D discretizationSettings(std::nullopt, std::numbers::pi / 8.0);
    RCDTMesher mesher(converter.getGeometryCollection(), converter.getTopology(), discretizationSettings);

    mesher.meshVolume();

    EXPECT_TRUE(mesher.getBoundaryDefects()->isClean());
}

} // namespace

TEST(RCDTMesherKeyholeTest, WallTurning270DegreesIsMeshed)
{
    expectMeshesWithoutDefects(makePlateWithKeyhole(0.03, 1.5 * std::numbers::pi));
}

TEST(RCDTMesherKeyholeTest, WallTurning350DegreesIsMeshed)
{
    expectMeshesWithoutDefects(makePlateWithKeyhole(0.08, 35.0 / 18.0 * std::numbers::pi));
}
