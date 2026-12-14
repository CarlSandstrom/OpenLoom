#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Meshing/Core/3D/RCDT/RCDTMesher.h"
#include "Meshing/Data/3D/BoundaryDefectReport3D.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"

#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <numbers>
#include <optional>

#include <gtest/gtest.h>

using namespace Meshing;

// ============================================================================
// RCDTMesherSteppedCylinderTest
//
// Cylinders of radius 10 and 10.02 fused end to end, as SteppedCylinderSurfaceMesh
// 10.02 1 builds them, leave a flat step ring 0.02 wide: far narrower than a
// restriction tessellation cell (about 0.17), and at 90 degrees to both
// neighbours, so no automatic composite absorbs it. Restriction sees the ring
// only through the surface's trim-following triangulation; on the grid alone
// this left 1,086 faces missing (OPE-257). Settings match the STEP examples.
// ============================================================================

TEST(RCDTMesherSteppedCylinderTest, StepRingNarrowerThanTessellationCellHasNoBoundaryDefects)
{
    constexpr double RADIUS_0 = 10.0;
    constexpr double RADIUS_1 = 10.02;
    constexpr double LENGTH = 1.0;
    gp_Dir axisZ(0.0, 0.0, 1.0);
    TopoDS_Shape cylinder0 = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), axisZ), RADIUS_0, LENGTH).Shape();
    TopoDS_Shape cylinder1 =
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, LENGTH), axisZ), RADIUS_1, LENGTH).Shape();
    Readers::TopoDS_ShapeConverter converter(BRepAlgoAPI_Fuse(cylinder0, cylinder1).Shape());

    Geometry3D::DiscretizationSettings3D discretizationSettings(std::nullopt, std::numbers::pi / 8.0, 2);
    RCDTMesher mesher(converter.getGeometryCollection(), converter.getTopology(), discretizationSettings,
                      SurfaceMesh3DQualitySettings{});
    mesher.meshSurface();

    EXPECT_TRUE(mesher.getBoundaryDefects()->defects.empty());
}
