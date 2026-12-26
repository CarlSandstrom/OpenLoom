#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "Meshing/Data/3D/VolumeMesh3D.h"
#include "ThinCapBox.h"

#include <algorithm>
#include <array>
#include <set>

#include <gtest/gtest.h>

using namespace Meshing;

namespace
{

/// The ThinCap model with exudation at the given bound and nothing after it.
VolumeMesh3D meshThinCapBox(double sliverDihedralAngleDegrees)
{
    SurfaceMesh3DQualitySettings quality;
    quality.sliverDihedralAngleDegrees = sliverDihedralAngleDegrees;
    // Smoothing and perturbation move nodes and swapping changes the
    // tetrahedra, so with all three off the runs keep the refined mesh and
    // differ only by exudation.
    quality.smoothingIterations = 0;
    quality.sliverPerturbationPasses = 0;
    quality.sliverSwapPasses = 0;
    return TestSupport::meshThinCapBox(quality);
}

std::set<std::array<NodeId, 3>> sortedTriangles(const VolumeMesh3D& mesh)
{
    std::set<std::array<NodeId, 3>> triangles;
    for (auto triangle : mesh.boundaryTriangles)
    {
        std::sort(triangle.begin(), triangle.end());
        triangles.insert(triangle);
    }
    return triangles;
}

} // namespace

// Exudation changes weights, never positions, and undoes any change that
// alters a restricted face: the boundary mesh must come out exactly as
// refinement left it, while the slivers inside the thin cap improve.
TEST(SliverExuderTest, ThinCapSliversImproveWithoutTouchingTheBoundary)
{
    auto plain = meshThinCapBox(0.0);
    auto exuded = meshThinCapBox(15.0);

    EXPECT_EQ(exuded.nodes, plain.nodes);
    EXPECT_EQ(sortedTriangles(exuded), sortedTriangles(plain));

    EXPECT_LT(TestSupport::worstDihedralAngle(plain), 1.0);
    EXPECT_GT(TestSupport::worstDihedralAngle(exuded), 5.0);
}
