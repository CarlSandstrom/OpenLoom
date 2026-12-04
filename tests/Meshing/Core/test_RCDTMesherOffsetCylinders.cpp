#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Meshing/Core/3D/RCDT/RCDTMesher.h"
#include "Meshing/Data/3D/BoundaryDefectReport3D.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "OffsetCylindersShape.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"

#include <numbers>
#include <optional>

#include <gtest/gtest.h>

using namespace Meshing;

// ============================================================================
// RCDTMesherOffsetCylindersTest
//
// Two cylinders fused with offset axes (OffsetCylindersShape.h) leave two
// crescent faces far narrower than any protecting ball, as on the bore of
// Flanged_Housing.step (OPE-259). Settings match the STEP examples.
// ============================================================================

namespace
{

BoundaryDefectReport3D meshAndReportDefects(const Readers::TopoDS_ShapeConverter& converter,
                                            const Topology3D::Topology3D& topology)
{
    Geometry3D::DiscretizationSettings3D discretizationSettings(std::nullopt, std::numbers::pi / 8.0, 2);
    RCDTMesher mesher(converter.getGeometryCollection(), topology, discretizationSettings, SurfaceMesh3DQualitySettings{});
    mesher.meshSurface();
    return *mesher.getBoundaryDefects();
}

} // namespace

// Characterises the problem composites solve.
TEST(RCDTMesherOffsetCylindersTest, WithoutCompositeHasBoundaryDefects)
{
    Readers::TopoDS_ShapeConverter converter(TestSupport::buildOffsetCylindersSolid());

    auto defects = meshAndReportDefects(converter, converter.getTopology());

    EXPECT_FALSE(defects.defects.empty());
}
