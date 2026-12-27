#include "Meshing/Core/3D/RCDT/RestrictedFaceAudit.h"

#include "Common/Types.h"
#include "Meshing/Connectivity/EdgeKey.h"
#include "Meshing/Connectivity/FaceKey.h"
#include "Meshing/Core/3D/RCDT/RestrictedFaceTypes.h"
#include "Meshing/Data/3D/MeshData3D.h"
#include "Meshing/Data/3D/MeshMutator3D.h"
#include "Meshing/Data/CurveSegmentManager.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"
#include "Topology/CompositeSurfaceCollection.h"
#include "Topology/CompositeTopologyBuilder.h"
#include "Topology/Topology3D.h"

#include <BRepPrimAPI_MakeCylinder.hxx>

#include <algorithm>
#include <cstddef>
#include <string>
#include <vector>

#include <gtest/gtest.h>

using namespace Meshing;

// ============================================================================
// RestrictedFaceAuditTest -- findNonManifoldEdges
//
// RCDTMesher::meshVolume() refuses a restricted boundary with holes by
// counting the MissingFace edges this reports. On a surface interior (no model
// curve), an edge needs exactly two restricted faces.
// ============================================================================

namespace
{

constexpr const char* SURFACE_ID = "surface";

// A unit square on z = 0, every node on SURFACE_ID and none on a curve.
struct SquareSetup
{
    MeshData3D meshData;
    NodeId n0{0};
    NodeId n1{0};
    NodeId n2{0};
    NodeId n3{0};

    SquareSetup()
    {
        MeshMutator3D mutator(meshData);
        n0 = mutator.addBoundaryNode(Point3D(0.0, 0.0, 0.0), {SURFACE_ID});
        n1 = mutator.addBoundaryNode(Point3D(1.0, 0.0, 0.0), {SURFACE_ID});
        n2 = mutator.addBoundaryNode(Point3D(1.0, 1.0, 0.0), {SURFACE_ID});
        n3 = mutator.addBoundaryNode(Point3D(0.0, 1.0, 0.0), {SURFACE_ID});
    }
};

} // namespace

// A single triangle isn't closed: all 3 of its edges carry one face, not two.
TEST(RestrictedFaceAuditTest, FindNonManifoldEdges_SingleFace_AllThreeEdgesAreMissingAFace)
{
    const SquareSetup setup;
    const RestrictedFaceMap faces{{FaceKey(setup.n0, setup.n1, setup.n2), SURFACE_ID}};

    const auto defects = RestrictedFaceAudit::findNonManifoldEdges(faces, {}, {}, setup.meshData);

    ASSERT_EQ(defects.size(), 3u);
    for (const auto& defect : defects)
    {
        EXPECT_EQ(defect.surfaceId, SURFACE_ID);
        EXPECT_EQ(defect.defect, RestrictedEdgeDefect::MissingFace);
    }
}

// The square split along its diagonal: the shared diagonal carries two faces
// and is not reported; the 4 outer edges carry one each and are.
TEST(RestrictedFaceAuditTest, FindNonManifoldEdges_SharedEdgeNotReported_OpenBoundaryIs)
{
    const SquareSetup setup;
    const RestrictedFaceMap faces{{FaceKey(setup.n0, setup.n1, setup.n2), SURFACE_ID},
                                  {FaceKey(setup.n0, setup.n2, setup.n3), SURFACE_ID}};

    const auto defects = RestrictedFaceAudit::findNonManifoldEdges(faces, {}, {}, setup.meshData);

    ASSERT_EQ(defects.size(), 4u);
    for (const auto& defect : defects)
        EXPECT_FALSE(defect.edge == EdgeKey(setup.n0, setup.n2));
}

// The square split along its diagonal, one triangle restricted to each member
// of a composite: the diagonal is one surface's interior, not a mismatch, and
// the open edges are reported by the composite's id (OPE-259).
TEST(RestrictedFaceAuditTest, FindNonManifoldEdges_CompositeMembersCountAsOneSurface)
{
    const SquareSetup setup;
    const RestrictedFaceMap faces{{FaceKey(setup.n0, setup.n1, setup.n2), "face_1"},
                                  {FaceKey(setup.n0, setup.n2, setup.n3), "face_6"}};
    Topology3D::CompositeSurfaceCollection composites;
    composites.add("bore", {"face_1", "face_6"});

    const auto defects = RestrictedFaceAudit::findNonManifoldEdges(faces, {}, composites, setup.meshData);

    ASSERT_EQ(defects.size(), 4u);
    for (const auto& defect : defects)
    {
        EXPECT_FALSE(defect.edge == EdgeKey(setup.n0, setup.n2));
        EXPECT_EQ(defect.surfaceId, "bore");
        EXPECT_EQ(defect.defect, RestrictedEdgeDefect::MissingFace);
    }
}

// ============================================================================
// RestrictedFaceAuditTest -- findFoldedEdges
//
// RCDTMesher::meshSurface() refuses a surface mesh with two triangles folded
// onto each other. Only the fold is a defect: any number of faces may meet on
// one edge.
// ============================================================================

// A flat sliver, one node lifted off the plane by far less than its size, with
// all four of its faces restricted. Each of its four outer
// edges carries two faces lying on top of each other; on the two diagonals the
// faces lie on opposite sides and continue each other.
TEST(RestrictedFaceAuditTest, FindFoldedEdges_AllFourFacesOfAFlatSliver_OuterEdgesAreFolded)
{
    MeshData3D meshData;
    MeshMutator3D mutator(meshData);
    auto node0 = mutator.addBoundaryNode(Point3D(0.0, 0.0, 0.0), {SURFACE_ID});
    auto node1 = mutator.addBoundaryNode(Point3D(1.0, 0.0, 0.0), {SURFACE_ID});
    auto node2 = mutator.addBoundaryNode(Point3D(1.0, 1.0, 0.0), {SURFACE_ID});
    auto node3 = mutator.addBoundaryNode(Point3D(0.0, 1.0, 1e-9), {SURFACE_ID});
    RestrictedFaceMap faces{{FaceKey(node0, node1, node2), SURFACE_ID},
                            {FaceKey(node0, node1, node3), SURFACE_ID},
                            {FaceKey(node0, node2, node3), SURFACE_ID},
                            {FaceKey(node1, node2, node3), SURFACE_ID}};

    auto folded = RestrictedFaceAudit::findFoldedEdges(faces, {}, {}, meshData);

    ASSERT_EQ(folded.size(), 4u);
    for (auto& defect : folded)
    {
        EXPECT_FALSE(defect.edge == EdgeKey(node0, node2));
        EXPECT_FALSE(defect.edge == EdgeKey(node1, node3));
        EXPECT_EQ(defect.surfaceId, SURFACE_ID);
        EXPECT_EQ(defect.defect, RestrictedEdgeDefect::FoldedFaces);
    }
}

// Two faces continuing each other across an edge are not folded.
TEST(RestrictedFaceAuditTest, FindFoldedEdges_SquareSplitAlongDiagonal_NothingFolded)
{
    SquareSetup setup;
    RestrictedFaceMap faces{{FaceKey(setup.n0, setup.n1, setup.n2), SURFACE_ID},
                            {FaceKey(setup.n0, setup.n2, setup.n3), SURFACE_ID}};

    EXPECT_TRUE(RestrictedFaceAudit::findFoldedEdges(faces, {}, {}, setup.meshData).empty());
}

// Three surfaces meeting on one edge, as at a triple line of a multiphase
// microstructure: three faces on the edge, none folded.
TEST(RestrictedFaceAuditTest, FindFoldedEdges_ThreeSurfacesMeetingOnAnEdge_NothingFolded)
{
    MeshData3D meshData;
    MeshMutator3D mutator(meshData);
    auto bottom = mutator.addBoundaryNode(Point3D(0.0, 0.0, 0.0), {});
    auto top = mutator.addBoundaryNode(Point3D(0.0, 0.0, 1.0), {});
    auto apex0 = mutator.addBoundaryNode(Point3D(1.0, 0.0, 0.5), {"phase_0"});
    auto apex1 = mutator.addBoundaryNode(Point3D(-0.5, 0.866, 0.5), {"phase_1"});
    auto apex2 = mutator.addBoundaryNode(Point3D(-0.5, -0.866, 0.5), {"phase_2"});
    RestrictedFaceMap faces{{FaceKey(bottom, top, apex0), "phase_0"},
                            {FaceKey(bottom, top, apex1), "phase_1"},
                            {FaceKey(bottom, top, apex2), "phase_2"}};

    EXPECT_TRUE(RestrictedFaceAudit::findFoldedEdges(faces, {}, {}, meshData).empty());
}

// The flat sliver's faces on a member of a composite are reported by the
// composite's id, as every other defect is.
TEST(RestrictedFaceAuditTest, FindFoldedEdges_FaceInComposite_ReportedByCompositeId)
{
    MeshData3D meshData;
    MeshMutator3D mutator(meshData);
    auto node0 = mutator.addBoundaryNode(Point3D(0.0, 0.0, 0.0), {"face_1"});
    auto node1 = mutator.addBoundaryNode(Point3D(1.0, 0.0, 0.0), {"face_1"});
    auto node2 = mutator.addBoundaryNode(Point3D(1.0, 1.0, 0.0), {"face_1"});
    auto node3 = mutator.addBoundaryNode(Point3D(0.0, 1.0, 1e-9), {"face_1"});
    RestrictedFaceMap faces{{FaceKey(node0, node1, node2), "face_1"},
                            {FaceKey(node0, node1, node3), "face_1"},
                            {FaceKey(node0, node2, node3), "face_1"},
                            {FaceKey(node1, node2, node3), "face_1"}};
    Topology3D::CompositeSurfaceCollection composites;
    composites.add("bore", {"face_1", "face_6"});

    auto folded = RestrictedFaceAudit::findFoldedEdges(faces, {}, composites, meshData);

    ASSERT_FALSE(folded.empty());
    for (auto& defect : folded)
        EXPECT_EQ(defect.surfaceId, "bore");
}

namespace
{

// Two faces 0.3 degrees apart about the edge (bottom, top), which lies on the
// curve "edge_1" between surface_a and surface_b.
struct KnifeEdgeSetup
{
    MeshData3D meshData;
    NodeId bottom{0};
    NodeId top{0};
    NodeId apex0{0};
    NodeId apex1{0};
    EdgeToAdjacentSurfacesMap edgeToAdjacentSurfaces{{"edge_1", {"surface_a", "surface_b"}}};

    KnifeEdgeSetup()
    {
        MeshMutator3D mutator(meshData);
        bottom = mutator.addBoundaryNode(Point3D(0.0, 0.0, 0.0), {"surface_a", "surface_b"});
        top = mutator.addBoundaryNode(Point3D(0.0, 0.0, 1.0), {"surface_a", "surface_b"});
        apex0 = mutator.addBoundaryNode(Point3D(1.0, 0.0, 0.5), {"surface_a"});
        apex1 = mutator.addBoundaryNode(Point3D(1.0, 0.005, 0.5), {"surface_b"});
        CurveSegmentManager curveSegmentManager;
        curveSegmentManager.addSegment({bottom, top, "edge_1"});
        mutator.setCurveSegmentManager(std::move(curveSegmentManager));
    }
};

} // namespace

// The CAD may close to a knife edge along a curve: faces on its two surfaces
// close together about it are no overlap.
TEST(RestrictedFaceAuditTest, FindFoldedEdges_KnifeEdgeBetweenTheCurvesSurfaces_NothingFolded)
{
    KnifeEdgeSetup setup;
    RestrictedFaceMap faces{{FaceKey(setup.bottom, setup.top, setup.apex0), "surface_a"},
                            {FaceKey(setup.bottom, setup.top, setup.apex1), "surface_b"}};

    EXPECT_TRUE(RestrictedFaceAudit::findFoldedEdges(faces, setup.edgeToAdjacentSurfaces, {}, setup.meshData).empty());
}

// The same two faces both on one of the curve's surfaces do overlap.
TEST(RestrictedFaceAuditTest, FindFoldedEdges_FoldWithinOneOfTheCurvesSurfaces_IsFolded)
{
    KnifeEdgeSetup setup;
    RestrictedFaceMap faces{{FaceKey(setup.bottom, setup.top, setup.apex0), "surface_a"},
                            {FaceKey(setup.bottom, setup.top, setup.apex1), "surface_a"}};

    auto folded = RestrictedFaceAudit::findFoldedEdges(faces, setup.edgeToAdjacentSurfaces, {}, setup.meshData);

    ASSERT_EQ(folded.size(), 1u);
    EXPECT_TRUE(folded.front().edge == EdgeKey(setup.bottom, setup.top));
    EXPECT_EQ(folded.front().surfaceId, "surface_a");
}

// ============================================================================
// RestrictedFaceAuditTest -- findUnmeshedSurfaces
//
// A surface without a single restricted face has no edge for the checks above
// to look at, so it has to be found from the topology (OPE-284).
// ============================================================================

namespace
{

// The three surfaces of a cylinder: its side and its two end caps. Only the
// topology is read, so the restricted faces may have any nodes.
struct CylinderSurfaces
{
    Readers::TopoDS_ShapeConverter converter{BRepPrimAPI_MakeCylinder(1.0, 2.0).Shape()};
    std::vector<std::string> ids = converter.getTopology().getAllSurfaceIds();

    CylinderSurfaces() { std::ranges::sort(ids); }

    // All three surfaces as one composite.
    Topology3D::Topology3D buildTopologyWithComposite(const std::string& compositeId) const
    {
        return Topology3D::CompositeTopologyBuilder::build(converter.getTopology(), {{compositeId, ids}});
    }
};

// One restricted face on each of the given surfaces.
RestrictedFaceMap facesOn(const std::vector<std::string>& surfaceIds)
{
    RestrictedFaceMap faces;
    for (std::size_t index = 0; index < surfaceIds.size(); ++index)
        faces[FaceKey(NodeId{3 * index}, NodeId{3 * index + 1}, NodeId{3 * index + 2})] = surfaceIds[index];
    return faces;
}

} // namespace

TEST(RestrictedFaceAuditTest, FindUnmeshedSurfaces_SurfaceWithoutAFaceIsReturned)
{
    CylinderSurfaces surfaces;
    ASSERT_EQ(surfaces.ids.size(), 3u);

    auto unmeshed =
        RestrictedFaceAudit::findUnmeshedSurfaces(facesOn({surfaces.ids[1]}), surfaces.converter.getTopology());

    EXPECT_EQ(unmeshed, (std::vector<std::string>{surfaces.ids[0], surfaces.ids[2]}));
}

TEST(RestrictedFaceAuditTest, FindUnmeshedSurfaces_EverySurfaceCovered_Empty)
{
    CylinderSurfaces surfaces;

    auto unmeshed =
        RestrictedFaceAudit::findUnmeshedSurfaces(facesOn(surfaces.ids), surfaces.converter.getTopology());

    EXPECT_TRUE(unmeshed.empty());
}

TEST(RestrictedFaceAuditTest, FindUnmeshedSurfaces_CompositeWithAFaceOnOneMember_Empty)
{
    CylinderSurfaces surfaces;
    auto topology = surfaces.buildTopologyWithComposite("whole");

    EXPECT_TRUE(RestrictedFaceAudit::findUnmeshedSurfaces(facesOn({surfaces.ids[0]}), topology).empty());
}

TEST(RestrictedFaceAuditTest, FindUnmeshedSurfaces_CompositeWithoutAFaceIsReturnedOnce)
{
    CylinderSurfaces surfaces;
    auto topology = surfaces.buildTopologyWithComposite("whole");

    EXPECT_EQ(RestrictedFaceAudit::findUnmeshedSurfaces({}, topology), std::vector<std::string>{"whole"});
}
