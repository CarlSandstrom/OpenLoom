#include "CoincidentFaceShapes.h"
#include "Common/Exceptions/MeshException.h"
#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Meshing/Core/3D/General/CoincidentSurfaceFinder.h"
#include "Meshing/Core/3D/RCDT/RCDTMesher.h"
#include "Meshing/Data/3D/BoundaryDefectReport3D.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"
#include "VolumeMeshMeasure.h"

#include <array>
#include <cstddef>
#include <numbers>
#include <optional>
#include <string>

#include <gtest/gtest.h>

using namespace Meshing;

// ============================================================================
// RCDTMesherCoincidentFacesTest
//
// A mesh point where two CAD faces lie on each other is on both, so refinement
// never ends there. Slits are removed first; anything else is refused.
// ============================================================================

namespace
{

const Geometry3D::DiscretizationSettings3D DISCRETIZATION_SETTINGS(std::nullopt, std::numbers::pi / 8.0);

void expectMeshesAsPlainBox(const TopoDS_Shape& shape, std::size_t slitCount)
{
    Readers::TopoDS_ShapeConverter converter(shape);
    RCDTMesher mesher(converter.getGeometryCollection(), converter.getTopology(), DISCRETIZATION_SETTINGS);

    mesher.meshVolume();

    EXPECT_NEAR(TestSupport::computeVolume(*mesher.getVolumeMesh()), 1000.0, 1e-6);
    EXPECT_TRUE(mesher.getBoundaryDefects()->isClean());
    EXPECT_EQ(mesher.getBoundaryDefects()->removedSlits.size(), slitCount);
}

void expectRefusedNaming(const Readers::TopoDS_ShapeConverter& converter,
                         const std::array<std::string, 2>& surfaceIds,
                         const SurfaceMesh3DQualitySettings& qualitySettings,
                         const std::string& reason)
{
    RCDTMesher mesher(converter.getGeometryCollection(), converter.getTopology(), DISCRETIZATION_SETTINGS, qualitySettings);
    try
    {
        mesher.meshVolume();
        FAIL() << "Coincident faces were not refused";
    }
    catch (const OpenLoom::MeshException& exception)
    {
        EXPECT_EQ(exception.code(), OpenLoom::MeshException::ErrorCode::INVALID_OPERATION);
        std::string message = exception.what();
        EXPECT_NE(message.find(surfaceIds[0] + " and " + surfaceIds[1]), std::string::npos) << message;
        EXPECT_NE(message.find(reason), std::string::npos) << message;
    }
}

void expectTouchingSolidsRefused(const TopoDS_Shape& shape)
{
    Readers::TopoDS_ShapeConverter converter(shape);
    auto coincident = CoincidentSurfaceFinder::find(converter.getGeometryCollection(), converter.getTopology());
    ASSERT_EQ(coincident.otherPairs.size(), 1u);

    expectRefusedNaming(converter, coincident.otherPairs[0], {}, "coincident surfaces");
}

} // namespace

TEST(RCDTMesherCoincidentFacesTest, BoxWithASlitIsMeshedWithoutIt)
{
    expectMeshesAsPlainBox(TestSupport::makeSlitBox({5.0}), 1);
}

TEST(RCDTMesherCoincidentFacesTest, BoxWithTwoSlitsIsMeshedWithoutThem)
{
    expectMeshesAsPlainBox(TestSupport::makeSlitBox({3.0, 7.0}), 2);
}

TEST(RCDTMesherCoincidentFacesTest, SlitIsRefusedWhenNotToBeRemoved)
{
    Readers::TopoDS_ShapeConverter converter(TestSupport::makeSlitBox({5.0}));
    auto coincident = CoincidentSurfaceFinder::find(converter.getGeometryCollection(), converter.getTopology());
    ASSERT_EQ(coincident.slits.size(), 1u);
    SurfaceMesh3DQualitySettings qualitySettings;
    qualitySettings.removeSlits = false;

    expectRefusedNaming(converter, coincident.slits[0].surfaceIds, qualitySettings, "removeSlits");
}

TEST(RCDTMesherCoincidentFacesTest, SmallBoxStandingOnALargerOneIsRefused)
{
    expectTouchingSolidsRefused(TestSupport::makeBoxStandingOnLargerBox());
}

TEST(RCDTMesherCoincidentFacesTest, EqualStackedBoxesAreRefused)
{
    expectTouchingSolidsRefused(TestSupport::makeStackedEqualBoxes());
}

// Both share whole edges, as the closed end of a slit does, but removing the
// faces between them would merge two solids.
TEST(RCDTMesherCoincidentFacesTest, StackedBoxesSharingTheirEdgesAreRefused)
{
    expectTouchingSolidsRefused(TestSupport::makeSewnStackedBoxes());
}

TEST(RCDTMesherCoincidentFacesTest, StackedBoxesSharingAFaceAreRefused)
{
    expectTouchingSolidsRefused(TestSupport::makeGluedStackedBoxes());
}

TEST(RCDTMesherCoincidentFacesTest, ModelThatIsOnlyASlitIsRefused)
{
    Readers::TopoDS_ShapeConverter converter(TestSupport::makeTwoFacedSheet());
    auto coincident = CoincidentSurfaceFinder::find(converter.getGeometryCollection(), converter.getTopology());
    ASSERT_EQ(coincident.slits.size(), 1u);

    expectRefusedNaming(converter, coincident.slits[0].surfaceIds, {}, "nothing to mesh");
}
