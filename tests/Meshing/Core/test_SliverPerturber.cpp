#include "Meshing/Core/3D/General/SliverPerturber.h"

#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Meshing/Core/3D/General/ElementGeometry3D.h"
#include "Meshing/Core/3D/General/RobustPredicates3D.h"
#include "Meshing/Data/3D/SurfaceMesh3D.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "Topology/CompositeSurfaceCollection.h"

#include <array>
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
