#include "ExampleShapes3D.h"
#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Meshing/Core/3D/RCDT/RCDTMesher.h"
#include "Meshing/Data/3D/BoundaryDefectReport3D.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"

#include <numbers>
#include <optional>

#include <gtest/gtest.h>

using namespace Meshing;

// ============================================================================
// RCDTMesherZFoldTest
//
// clip-4's face_17 wing, reduced: a strip 0.0132 long folded at 17.5° between
// two parallel faces 0.004 apart, meshed at clip-4's minimum feature width.
// The step is narrower than that width, so the fold curves' protecting balls
// are held at the floor and the mesh irons the Z flat. Every defect it leaves
// must be attributed to the feature below the minimum feature width (OPE-278).
// Settings match ZFoldSurface.
// ============================================================================

TEST(RCDTMesherZFoldTest, FlagsEveryFoldDefectBelowMinimumFeatureWidth)
{
    Readers::TopoDS_ShapeConverter converter(ExampleShapes3D::buildZFoldPrism());
    Geometry3D::DiscretizationSettings3D discretizationSettings(std::nullopt, std::numbers::pi / 8.0, 2);
    SurfaceMesh3DQualitySettings qualitySettings;
    qualitySettings.minimumFeatureWidth = ExampleShapes3D::Z_FOLD_MINIMUM_FEATURE_WIDTH;

    RCDTMesher mesher(converter.getGeometryCollection(), converter.getTopology(), discretizationSettings,
                      qualitySettings);
    mesher.meshSurface();

    auto& defects = mesher.getBoundaryDefects()->defects;
    ASSERT_FALSE(defects.empty());
    for (auto& defect : defects)
        EXPECT_TRUE(defect.belowMinimumFeatureWidth)
            << "defect on " << defect.surfaceId << " at " << defect.endpoints[0].transpose();
}
