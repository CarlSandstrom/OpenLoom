#include "Meshing/Core/3D/General/SliverPerturber.h"

#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Meshing/Core/3D/General/ElementGeometry3D.h"
#include "Meshing/Core/3D/General/RobustPredicates3D.h"
#include "Meshing/Core/3D/Volume/VolumeMesher3D.h"
#include "Meshing/Data/3D/SurfaceMesh3D.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "Meshing/Data/3D/VolumeMesh3D.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"
#include "Topology/CompositeSurfaceCollection.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <array>
#include <numbers>
#include <set>
#include <vector>

#include <gtest/gtest.h>

using namespace Meshing;

namespace
{

Geometry3D::GeometryCollection3D emptyGeometry()
{
    return Geometry3D::GeometryCollection3D({}, {}, {}, Eigen::AlignedBox3d());
}

double dihedralAngleOf(const std::array<NodeId, 4>& tetrahedron, const SurfaceMesh3D& mesh)
{
    return ElementGeometry3D::computeMinimumDihedralAngle(
        {mesh.nodes[tetrahedron[0].value()], mesh.nodes[tetrahedron[1].value()], mesh.nodes[tetrahedron[2].value()],
         mesh.nodes[tetrahedron[3].value()]});
}

int orientationOf(const std::array<NodeId, 4>& tetrahedron, const SurfaceMesh3D& mesh)
{
    return RobustPredicates3D::orientationSign(mesh.nodes[tetrahedron[0].value()], mesh.nodes[tetrahedron[1].value()],
                                               mesh.nodes[tetrahedron[2].value()], mesh.nodes[tetrahedron[3].value()]);
}

/// The ThinCapBoxVolume example's model, a 10 mm box with a pocket cut from
/// below that leaves a 1 mm cap, meshed with smoothing off so the only moves
/// are the perturber's.
VolumeMesh3D meshThinCapBox(std::size_t perturbationPasses)
{
    TopoDS_Shape box = BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shape();
    TopoDS_Shape pocket = BRepPrimAPI_MakeBox(gp_Pnt(2.0, 2.0, 0.0), 6.0, 6.0, 9.0).Shape();
    Readers::TopoDS_ShapeConverter converter(BRepAlgoAPI_Cut(box, pocket).Shape());

    SurfaceMesh3DQualitySettings quality;
    quality.smoothingIterations = 0;
    quality.sliverPerturbationPasses = perturbationPasses;

    VolumeMesher3D mesher(converter.getGeometryCollection(), converter.getTopology(),
                          Geometry3D::DiscretizationSettings3D(std::nullopt, std::numbers::pi / 8.0), quality);
    mesher.mesh();
    return *mesher.getMesh();
}

template <std::size_t N>
std::set<std::array<NodeId, N>> sortedCells(const std::vector<std::array<NodeId, N>>& cells)
{
    std::set<std::array<NodeId, N>> sorted;
    for (auto cell : cells)
    {
        std::sort(cell.begin(), cell.end());
        sorted.insert(cell);
    }
    return sorted;
}

double worstDihedralAngle(const VolumeMesh3D& mesh)
{
    double worst = 180.0;
    for (auto& tetrahedron : mesh.tetrahedra)
        worst = std::min(worst, ElementGeometry3D::computeMinimumDihedralAngle(
                                    {mesh.nodes[tetrahedron[0].value()], mesh.nodes[tetrahedron[1].value()],
                                     mesh.nodes[tetrahedron[2].value()], mesh.nodes[tetrahedron[3].value()]}));
    return worst;
}

} // namespace

// A flat tetrahedron over a fixed equilateral base: its apex, the one vertex
// on no curve and no surface, sits barely above the base. The perturber may
// move only the apex, and must lift it without turning the tetrahedron over.
TEST(SliverPerturberTest, RaisesAHandBuiltSliver)
{
    SurfaceMesh3D mesh;
    mesh.nodes = {Point3D(0.0, 0.0, 0.0), Point3D(1.0, 0.0, 0.0), Point3D(0.5, 0.866, 0.0), Point3D(0.5, 0.29, 0.02)};
    mesh.edgeNodeIds = {{"base", {NodeId{0}, NodeId{1}, NodeId{2}}}};
    std::vector<std::array<NodeId, 4>> tetrahedra{{NodeId{0}, NodeId{1}, NodeId{2}, NodeId{3}}};
    auto before = mesh;

    SliverPerturber::perturb(emptyGeometry(), Topology3D::CompositeSurfaceCollection(), mesh, tetrahedra,
                             SurfaceMesh3DQualitySettings());

    EXPECT_GT(dihedralAngleOf(tetrahedra[0], mesh), dihedralAngleOf(tetrahedra[0], before) + 1.0);
    EXPECT_EQ(orientationOf(tetrahedra[0], mesh), orientationOf(tetrahedra[0], before));
    for (std::size_t index = 0; index < 3; ++index)
        EXPECT_EQ(mesh.nodes[index], before.nodes[index]);
}

// Perturbation moves nodes, never the connectivity: both meshes have the same
// tetrahedra and boundary triangles, the curve nodes sit where they were, and
// the worst tetrahedron is better.
TEST(SliverPerturberTest, MovesNeitherCurveNodesNorConnectivity)
{
    auto plain = meshThinCapBox(0);
    auto perturbed = meshThinCapBox(10);

    EXPECT_EQ(sortedCells(perturbed.tetrahedra), sortedCells(plain.tetrahedra));
    EXPECT_EQ(sortedCells(perturbed.boundaryTriangles), sortedCells(plain.boundaryTriangles));
    ASSERT_EQ(perturbed.boundaryEdgeNodeIds, plain.boundaryEdgeNodeIds);
    for (auto& [edgeId, nodeIds] : plain.boundaryEdgeNodeIds)
        for (auto nodeId : nodeIds)
            EXPECT_EQ(perturbed.nodes[nodeId.value()], plain.nodes[nodeId.value()]) << edgeId;
    EXPECT_NE(perturbed.nodes, plain.nodes);
    EXPECT_GT(worstDihedralAngle(perturbed), worstDihedralAngle(plain));
}
