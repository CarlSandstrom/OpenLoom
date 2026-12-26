#include "Meshing/Core/3D/General/SliverSwapper.h"

#include "Meshing/Core/3D/General/ElementGeometry3D.h"
#include "Meshing/Core/3D/General/RobustPredicates3D.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "Meshing/Data/3D/VolumeMesh3D.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include <gtest/gtest.h>

using namespace Meshing;

namespace
{

// Node ids of the bipyramid: apex 0 below the polygon, apex 1 above it, and
// the polygon 2, 3, 4, counterclockwise seen from above.
const NodeId BELOW{0};
const NodeId ABOVE{1};
const std::array<NodeId, 3> POLYGON{NodeId{2}, NodeId{3}, NodeId{4}};

/// The bipyramid's six hull triangles, with no tetrahedra yet.
VolumeMesh3D bipyramid(const Point3D& below, const Point3D& above, const std::array<Point3D, 3>& polygon)
{
    VolumeMesh3D mesh;
    mesh.nodes = {below, above, polygon[0], polygon[1], polygon[2]};
    for (std::size_t corner = 0; corner < 3; ++corner)
    {
        auto next = (corner + 1) % 3;
        mesh.boundaryTriangles.push_back({BELOW, POLYGON[next], POLYGON[corner]});
        mesh.boundaryTriangles.push_back({ABOVE, POLYGON[corner], POLYGON[next]});
    }
    return mesh;
}

/// The bipyramid as three tetrahedra around its axis, the edge between the apexes.
VolumeMesh3D ringOfThree(const Point3D& below, const Point3D& above, const std::array<Point3D, 3>& polygon)
{
    auto mesh = bipyramid(below, above, polygon);
    for (std::size_t corner = 0; corner < 3; ++corner)
        mesh.tetrahedra.push_back({BELOW, ABOVE, POLYGON[corner], POLYGON[(corner + 1) % 3]});
    return mesh;
}

/// The bipyramid as two tetrahedra sharing the polygon.
VolumeMesh3D pairOfTwo(const Point3D& below, const Point3D& above, const std::array<Point3D, 3>& polygon)
{
    auto mesh = bipyramid(below, above, polygon);
    mesh.tetrahedra.push_back({BELOW, POLYGON[0], POLYGON[1], POLYGON[2]});
    mesh.tetrahedra.push_back({ABOVE, POLYGON[0], POLYGON[2], POLYGON[1]});
    return mesh;
}

std::array<Point3D, 4> pointsOf(const std::array<NodeId, 4>& tetrahedron, const VolumeMesh3D& mesh)
{
    return {mesh.nodes[tetrahedron[0].value()], mesh.nodes[tetrahedron[1].value()], mesh.nodes[tetrahedron[2].value()],
            mesh.nodes[tetrahedron[3].value()]};
}

/// The sign of det[b - a, c - a, d - a], positive in an extracted mesh, exactly.
/// orientationSign() takes its rows from the last point, so it is negated.
int orientationOf(const std::array<NodeId, 4>& tetrahedron, const VolumeMesh3D& mesh)
{
    auto points = pointsOf(tetrahedron, mesh);
    return -RobustPredicates3D::orientationSign(points[0], points[1], points[2], points[3]);
}

double volumeOf(const VolumeMesh3D& mesh)
{
    auto volume = 0.0;
    for (auto& tetrahedron : mesh.tetrahedra)
    {
        auto points = pointsOf(tetrahedron, mesh);
        volume += (points[1] - points[0]).dot((points[2] - points[0]).cross(points[3] - points[0])) / 6.0;
    }
    return volume;
}

double worstAngleOf(const VolumeMesh3D& mesh)
{
    auto worst = 180.0;
    for (auto& tetrahedron : mesh.tetrahedra)
        worst = std::min(worst, ElementGeometry3D::computeMinimumDihedralAngle(tetrahedron, mesh.nodes));
    return worst;
}

bool allPositive(const VolumeMesh3D& mesh)
{
    return std::all_of(mesh.tetrahedra.begin(), mesh.tetrahedra.end(),
                       [&](const std::array<NodeId, 4>& tetrahedron)
                       { return orientationOf(tetrahedron, mesh) > 0; });
}

// The axis pierces the polygon just inside its edge 2-3, so the ring
// tetrahedron (0, 1, 2, 3) is a 2 degree sliver; split across the polygon
// instead, the worst angle is 54.7 degrees.
const Point3D SLIVER_RING_BELOW{0.0, 0.0, -1.0};
const Point3D SLIVER_RING_ABOVE{0.0, 0.0, 1.0};
const std::array<Point3D, 3> SLIVER_RING_POLYGON{Point3D{1.0, 0.0, 0.0}, Point3D{-1.0, 0.05, 0.0}, Point3D{0.0, -1.0, 0.0}};

} // namespace

TEST(SliverSwapperTest, RemovesASliverByThreeTwoFlip)
{
    auto mesh = ringOfThree(SLIVER_RING_BELOW, SLIVER_RING_ABOVE, SLIVER_RING_POLYGON);
    ASSERT_TRUE(allPositive(mesh));
    ASSERT_LT(worstAngleOf(mesh), 15.0);
    auto volume = volumeOf(mesh);

    SliverSwapper::swap(mesh, SurfaceMesh3DQualitySettings{});

    EXPECT_EQ(mesh.tetrahedra.size(), 2u);
    EXPECT_TRUE(allPositive(mesh));
    EXPECT_GT(worstAngleOf(mesh), 15.0);
    EXPECT_NEAR(volumeOf(mesh), volume, 1e-12 * volume);
}

TEST(SliverSwapperTest, RemovesASliverByTwoThreeFlip)
{
    // Apexes 0.1 off a unit triangle: the pair are 9.5 degree slivers and the
    // ring of three around the axis is no worse than 18.9 degrees.
    auto mesh = pairOfTwo({0.1, 0.1, -0.1}, {0.1, 0.1, 0.1},
                          {Point3D{1.0, 0.0, 0.0}, Point3D{-0.5, 0.866, 0.0}, Point3D{-0.5, -0.866, 0.0}});
    ASSERT_TRUE(allPositive(mesh));
    ASSERT_LT(worstAngleOf(mesh), 15.0);
    auto volume = volumeOf(mesh);

    SliverSwapper::swap(mesh, SurfaceMesh3DQualitySettings{});

    EXPECT_EQ(mesh.tetrahedra.size(), 3u);
    EXPECT_TRUE(allPositive(mesh));
    EXPECT_GT(worstAngleOf(mesh), 15.0);
    EXPECT_NEAR(volumeOf(mesh), volume, 1e-12 * volume);
}

TEST(SliverSwapperTest, LeavesBoundaryEdgesAlone)
{
    auto mesh = ringOfThree(SLIVER_RING_BELOW, SLIVER_RING_ABOVE, SLIVER_RING_POLYGON);
    mesh.boundaryTriangles.push_back({BELOW, ABOVE, POLYGON[0]});
    auto tetrahedra = mesh.tetrahedra;

    SliverSwapper::swap(mesh, SurfaceMesh3DQualitySettings{});

    EXPECT_EQ(mesh.tetrahedra, tetrahedra);
}

TEST(SliverSwapperTest, RemovesAFlatTetrahedron)
{
    // The axis meets the polygon on its edge 2-3, so the ring tetrahedron
    // (0, 1, 2, 3) has no volume.
    auto mesh = ringOfThree(SLIVER_RING_BELOW, SLIVER_RING_ABOVE,
                            {Point3D{1.0, 0.0, 0.0}, Point3D{-1.0, 0.0, 0.0}, Point3D{0.0, -1.0, 0.0}});
    ASSERT_EQ(orientationOf(mesh.tetrahedra[0], mesh), 0);
    auto volume = volumeOf(mesh);

    SliverSwapper::swap(mesh, SurfaceMesh3DQualitySettings{});

    EXPECT_EQ(mesh.tetrahedra.size(), 2u);
    EXPECT_TRUE(allPositive(mesh));
    EXPECT_NEAR(volumeOf(mesh), volume, 1e-12 * volume);
}
