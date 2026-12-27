#include "Common/Exceptions/MeshException.h"
#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Meshing/Core/3D/RCDT/RCDTMesher.h"
#include "Meshing/Data/3D/BoundaryDefectReport3D.h"
#include "Meshing/Data/3D/SurfaceMesh3D.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "Meshing/Data/3D/VolumeMesh3D.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"

#include <BRepPrimAPI_MakeBox.hxx>

#include <algorithm>
#include <array>
#include <cstddef>
#include <limits>
#include <numbers>
#include <optional>
#include <vector>

#include <gtest/gtest.h>

using namespace Meshing;

// ============================================================================
// RCDTMesherMaximumElementSizeTest
//
// SurfaceMesh3DQualitySettings::maximumElementSize on a 10 x 10 x 10 box,
// which without it meshes far coarser than the size asked for here.
// ============================================================================

namespace
{

constexpr double MAXIMUM_ELEMENT_SIZE = 2.0;

// Edges touching a protecting ball may reach sqrt(2) times the size, and
// smoothing moves nodes after that.
constexpr double LONGEST_EDGE_FACTOR = 1.5;

template <std::size_t NodeCount>
double longestEdge(const std::vector<std::array<NodeId, NodeCount>>& elements, const std::vector<Point3D>& nodes)
{
    double longest = 0.0;
    for (auto& nodeIds : elements)
        for (std::size_t i = 0; i < NodeCount; ++i)
            for (std::size_t j = i + 1; j < NodeCount; ++j)
                longest = std::max(longest, (nodes[nodeIds[i].value()] - nodes[nodeIds[j].value()]).norm());
    return longest;
}

} // namespace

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

TEST_F(RCDTMesherMaximumElementSizeTest, SurfaceEdgesStayWithinSize)
{
    SurfaceMesh3DQualitySettings qualitySettings;
    qualitySettings.maximumElementSize = MAXIMUM_ELEMENT_SIZE;
    auto mesher = makeMesher(qualitySettings);
    mesher.meshSurface();

    EXPECT_TRUE(mesher.getBoundaryDefects()->defects.empty());
    auto& mesh = *mesher.getSurfaceMesh();
    EXPECT_LE(longestEdge(mesh.triangles, mesh.nodes), LONGEST_EDGE_FACTOR * MAXIMUM_ELEMENT_SIZE);
}

TEST_F(RCDTMesherMaximumElementSizeTest, VolumeEdgesStayWithinSize)
{
    SurfaceMesh3DQualitySettings qualitySettings;
    qualitySettings.maximumElementSize = MAXIMUM_ELEMENT_SIZE;
    auto mesher = makeMesher(qualitySettings);
    mesher.meshVolume();

    EXPECT_TRUE(mesher.getBoundaryDefects()->defects.empty());
    auto& mesh = *mesher.getVolumeMesh();
    EXPECT_LE(longestEdge(mesh.tetrahedra, mesh.nodes), LONGEST_EDGE_FACTOR * MAXIMUM_ELEMENT_SIZE);
}

// The cap alone is no error, but a mesh coarser than the size asked for is.
TEST_F(RCDTMesherMaximumElementSizeTest, InsertionCapBeforeSizeIsReached_Throws)
{
    SurfaceMesh3DQualitySettings qualitySettings;
    qualitySettings.maxRefinementIterations = 0;
    EXPECT_NO_THROW(makeMesher(qualitySettings).meshSurface());

    qualitySettings.maximumElementSize = MAXIMUM_ELEMENT_SIZE;
    EXPECT_THROW(makeMesher(qualitySettings).meshSurface(), OpenLoom::MeshException);
    EXPECT_THROW(makeMesher(qualitySettings).meshVolume(), OpenLoom::MeshException);
}

// A size every element already meets must not turn the cap into an error.
TEST_F(RCDTMesherMaximumElementSizeTest, InsertionCapWithSizeAlreadyMet_DoesNotThrow)
{
    SurfaceMesh3DQualitySettings qualitySettings;
    qualitySettings.maxRefinementIterations = 0;
    qualitySettings.maximumElementSize = 100.0;
    EXPECT_NO_THROW(makeMesher(qualitySettings).meshSurface());
    EXPECT_NO_THROW(makeMesher(qualitySettings).meshVolume());
}

// Enough insertions for the surface (264 when written) but not for the inside.
TEST_F(RCDTMesherMaximumElementSizeTest, InsertionCapLeavingLargeTetrahedra_Throws)
{
    SurfaceMesh3DQualitySettings qualitySettings;
    qualitySettings.maxRefinementIterations = 300;
    qualitySettings.maximumElementSize = MAXIMUM_ELEMENT_SIZE;
    EXPECT_NO_THROW(makeMesher(qualitySettings).meshSurface());
    EXPECT_THROW(makeMesher(qualitySettings).meshVolume(), OpenLoom::MeshException);
}
