#include "Meshing/Core/3D/General/SliverSwapper.h"

#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Meshing/Core/3D/General/ElementGeometry3D.h"
#include "Meshing/Core/3D/General/RobustPredicates3D.h"
#include "Meshing/Core/3D/Volume/VolumeMesher3D.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "Meshing/Data/3D/VolumeMesh3D.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <numbers>
#include <set>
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

/// The ThinCapBoxVolume example's model, a 10 mm box with a pocket cut from
/// below that leaves a 1 mm cap.
VolumeMesh3D meshThinCapBox(std::size_t swapPasses)
{
    TopoDS_Shape box = BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shape();
    TopoDS_Shape pocket = BRepPrimAPI_MakeBox(gp_Pnt(2.0, 2.0, 0.0), 6.0, 6.0, 9.0).Shape();
    Readers::TopoDS_ShapeConverter converter(BRepAlgoAPI_Cut(box, pocket).Shape());

    SurfaceMesh3DQualitySettings quality;
    quality.sliverSwapPasses = swapPasses;

    VolumeMesher3D mesher(converter.getGeometryCollection(), converter.getTopology(),
                          Geometry3D::DiscretizationSettings3D(std::nullopt, std::numbers::pi / 8.0), quality);
    mesher.mesh();
    return *mesher.getMesh();
}

/// How many tetrahedra share each face, keyed by its sorted nodes.
std::map<std::array<NodeId, 3>, int> faceValences(const VolumeMesh3D& mesh)
{
    std::map<std::array<NodeId, 3>, int> valences;
    for (auto& tetrahedron : mesh.tetrahedra)
        for (std::size_t apex = 0; apex < 4; ++apex)
        {
            std::array<NodeId, 3> face{};
            std::size_t filled = 0;
            for (std::size_t corner = 0; corner < 4; ++corner)
                if (corner != apex) face[filled++] = tetrahedron[corner];
            std::sort(face.begin(), face.end());
            ++valences[face];
        }
    return valences;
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

// Swapping changes only tetrahedra: the nodes and the boundary are those of
// the same mesh unswapped, the tetrahedra still fill the same volume and meet
// face to face, and none is left below the sliver bound.
TEST(SliverSwapperTest, ThinCapKeepsBoundaryAndRaisesWorstAngle)
{
    auto plain = meshThinCapBox(0);
    auto swapped = meshThinCapBox(SurfaceMesh3DQualitySettings{}.sliverSwapPasses);

    EXPECT_EQ(swapped.nodes, plain.nodes);
    EXPECT_EQ(swapped.boundaryTriangles, plain.boundaryTriangles);
    EXPECT_EQ(swapped.boundaryFaceTriangleIds, plain.boundaryFaceTriangleIds);
    EXPECT_EQ(swapped.boundaryEdgeNodeIds, plain.boundaryEdgeNodeIds);
    EXPECT_NEAR(volumeOf(swapped), volumeOf(plain), 1e-12 * volumeOf(plain));
    EXPECT_TRUE(allPositive(swapped));

    std::set<std::array<NodeId, 3>> boundaryFaces;
    for (auto triangle : swapped.boundaryTriangles)
    {
        std::sort(triangle.begin(), triangle.end());
        boundaryFaces.insert(triangle);
    }
    auto valences = faceValences(swapped);
    for (auto& [face, valence] : valences)
        EXPECT_EQ(valence, boundaryFaces.contains(face) ? 1 : 2);
    for (auto& face : boundaryFaces)
        EXPECT_TRUE(valences.contains(face));

    EXPECT_LT(worstAngleOf(plain), 15.0);
    EXPECT_GT(worstAngleOf(swapped), 15.0);
}
