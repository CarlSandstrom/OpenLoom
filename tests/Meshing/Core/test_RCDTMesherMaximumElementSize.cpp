#include "Common/Exceptions/MeshException.h"
#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Meshing/Core/3D/RCDT/RCDTMesher.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"

#include <BRepPrimAPI_MakeBox.hxx>

#include <limits>
#include <numbers>
#include <optional>

#include <gtest/gtest.h>

using namespace Meshing;

// ============================================================================
// RCDTMesherMaximumElementSizeTest
//
// SurfaceMesh3DQualitySettings::maximumElementSize on a 10 x 10 x 10 box,
// which without it meshes far coarser than the size asked for here.
// ============================================================================

class RCDTMesherMaximumElementSizeTest : public ::testing::Test
{
protected:
    RCDTMesher makeMesher(const SurfaceMesh3DQualitySettings& qualitySettings) const
    {
        return RCDTMesher(converter_.getGeometryCollection(), converter_.getTopology(),
                          Geometry3D::DiscretizationSettings3D(std::nullopt, std::numbers::pi / 8.0), qualitySettings);
    }

    Readers::TopoDS_ShapeConverter converter_{BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shape()};
};

TEST_F(RCDTMesherMaximumElementSizeTest, NonPositiveOrNonFinite_Throws)
{
    for (auto size : {0.0, -1.0, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
    {
        SurfaceMesh3DQualitySettings qualitySettings;
        qualitySettings.maximumElementSize = size;
        EXPECT_THROW(makeMesher(qualitySettings), OpenLoom::MeshException) << "maximumElementSize = " << size;
    }
}

// Curve segments cannot be shorter than the balls that protect them allow.
TEST_F(RCDTMesherMaximumElementSizeTest, BelowSmallestProtectingBall_Throws)
{
    SurfaceMesh3DQualitySettings qualitySettings;
    qualitySettings.minimumFeatureWidth = 1.0;
    qualitySettings.maximumElementSize = 0.5;
    auto mesher = makeMesher(qualitySettings);

    EXPECT_THROW(mesher.meshSurface(), OpenLoom::MeshException);
    EXPECT_THROW(mesher.meshVolume(), OpenLoom::MeshException);
}
