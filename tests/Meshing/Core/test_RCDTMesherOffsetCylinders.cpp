#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Geometry/3D/Base/ISurface3D.h"
#include "Meshing/Core/3D/RCDT/RCDTMesher.h"
#include "Meshing/Data/3D/BoundaryDefectReport3D.h"
#include "Meshing/Data/3D/SurfaceMesh3D.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "OffsetCylindersShape.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"
#include "SurfaceMeshTopology.h"
#include "Topology/CompositeTopologyBuilder.h"

#include <cmath>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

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

struct MeshedSurface
{
    SurfaceMesh3D mesh;
    BoundaryDefectReport3D defects;
};

MeshedSurface meshSurface(const Readers::TopoDS_ShapeConverter& converter,
                          const Topology3D::Topology3D& topology,
                          const SurfaceMesh3DQualitySettings& qualitySettings)
{
    Geometry3D::DiscretizationSettings3D discretizationSettings(std::nullopt, std::numbers::pi / 8.0);
    RCDTMesher mesher(converter.getGeometryCollection(), topology, discretizationSettings, qualitySettings);
    mesher.meshSurface();
    return {*mesher.getSurfaceMesh(), *mesher.getBoundaryDefects()};
}

/// Every face but the two end caps: both lateral faces and both crescents.
std::vector<std::string> boreSurfaceIds(const Readers::TopoDS_ShapeConverter& converter)
{
    std::vector<std::string> surfaceIds;
    for (auto& surfaceId : converter.getTopology().getAllSurfaceIds())
    {
        auto surface = converter.getGeometryCollection().getSurface(surfaceId);
        auto bounds = surface->getParameterBounds();
        auto x = surface->getPoint(0.5 * (bounds.getUMin() + bounds.getUMax()),
                                   0.5 * (bounds.getVMin() + bounds.getVMax()))
                     .x();
        auto onEndCap = std::abs(x) < 1e-9 || std::abs(x - 2.0 * TestSupport::OFFSET_CYLINDERS_LENGTH) < 1e-9;
        if (!onEndCap) surfaceIds.push_back(surfaceId);
    }
    return surfaceIds;
}

} // namespace

TEST(RCDTMesherOffsetCylindersTest, CompositeHasNoBoundaryDefects)
{
    Readers::TopoDS_ShapeConverter converter(TestSupport::buildOffsetCylindersSolid());
    auto members = boreSurfaceIds(converter);
    ASSERT_EQ(members.size(), 4u);
    auto topology = Topology3D::CompositeTopologyBuilder::build(converter.getTopology(), {{"bore", members}});

    auto meshed = meshSurface(converter, topology, {});

    EXPECT_TRUE(meshed.defects.isClean());

    // The dropped seams and crescent edges leave no curve to protect: a hole
    // along one would show here as an edge with a single triangle.
    auto meshTopology = TestSupport::computeSurfaceMeshTopology(meshed.mesh);
    auto unshared = meshTopology.edgesNotSharedBy(2);
    EXPECT_TRUE(unshared.empty()) << meshTopology.describe(unshared);
    EXPECT_EQ(meshTopology.eulerCharacteristic(), 2);

    // The output names the composite, not its members: two end caps and the bore.
    EXPECT_EQ(meshed.mesh.faceTriangleIds.size(), 3u);
    EXPECT_TRUE(meshed.mesh.faceTriangleIds.contains("bore"));
    for (auto& member : members)
        EXPECT_FALSE(meshed.mesh.faceTriangleIds.contains(member)) << member;
}

// Each crescent meets a lateral face at 90 degrees, but is far narrower than
// the minimum feature width, so it joins that face.
TEST(RCDTMesherOffsetCylindersTest, AutomaticCompositesHaveNoBoundaryDefects)
{
    Readers::TopoDS_ShapeConverter converter(TestSupport::buildOffsetCylindersSolid());

    auto meshed = meshSurface(converter, converter.getTopology(), {});

    EXPECT_TRUE(meshed.defects.isClean());
    EXPECT_EQ(meshed.defects.automaticComposites.size(), 2u);
}

// Characterises the problem composites solve, with the automatic ones off.
TEST(RCDTMesherOffsetCylindersTest, WithoutCompositeHasBoundaryDefects)
{
    Readers::TopoDS_ShapeConverter converter(TestSupport::buildOffsetCylindersSolid());

    SurfaceMesh3DQualitySettings qualitySettings;
    qualitySettings.compositeNarrowSurfaces = false;

    auto meshed = meshSurface(converter, converter.getTopology(), qualitySettings);

    EXPECT_FALSE(meshed.defects.defects.empty());
}
