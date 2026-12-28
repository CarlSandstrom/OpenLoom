#include "Common/Exceptions/MeshException.h"
#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Meshing/Core/3D/RCDT/RCDTMesher.h"
#include "Meshing/Core/3D/Surface/SurfaceMesher3D.h"
#include "Meshing/Core/3D/Volume/VolumeMesher3D.h"
#include "Meshing/Data/3D/BoundaryDefectReport3D.h"
#include "Meshing/Data/3D/SurfaceMesh3D.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"
#include "SurfaceMeshTopology.h"

#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRep_Builder.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <array>
#include <cstddef>
#include <functional>
#include <limits>
#include <map>
#include <numbers>
#include <optional>
#include <set>
#include <string>
#include <unordered_set>
#include <vector>

#include <gtest/gtest.h>

using namespace Meshing;

// ============================================================================
// RCDTMesherBoxTest
//
// End-to-end test: mesh a unit box using RCDTMesher.
// A box has 6 flat faces, 12 straight edges, 8 corners — the simplest
// non-trivial OCC solid for validating the full RCDT pipeline.
//
// Checks:
//   1. mesh() completes without throwing and produces non-empty output
//   2. The output covers all 6 faces
//   3. Every boundary edge node participates in at least one triangle
//   4. No duplicate triangles
//   5. Each face is triangulated as one disk
//   6. No degenerate (zero-area) triangles
//   7. The mesh is a closed 2-manifold (OPE-208)
//   8. A clean boundary reports no defects (OPE-15)
// ============================================================================

class RCDTMesherBoxTest : public ::testing::Test
{
protected:
    static constexpr double SIZE = 1.0;
    static constexpr int SEGMENTS_PER_EDGE = 2;

    static void SetUpTestSuite()
    {
        shape_ = BRepPrimAPI_MakeBox(SIZE, SIZE, SIZE).Shape();

        converter_ = std::make_unique<Readers::TopoDS_ShapeConverter>(shape_);

        Geometry3D::DiscretizationSettings3D discretizationSettings(SEGMENTS_PER_EDGE, std::nullopt);

        RCDTMesher mesher(converter_->getGeometryCollection(),
                          converter_->getTopology(),
                          discretizationSettings);

        mesher.meshSurface();
        mesh_ = *mesher.getSurfaceMesh();
        boundaryDefects_ = *mesher.getBoundaryDefects();
    }

    static void TearDownTestSuite()
    {
        converter_.reset();
    }

    static TopoDS_Shape shape_;
    static std::unique_ptr<Readers::TopoDS_ShapeConverter> converter_;
    static SurfaceMesh3D mesh_;
    static BoundaryDefectReport3D boundaryDefects_;
};

TopoDS_Shape RCDTMesherBoxTest::shape_;
std::unique_ptr<Readers::TopoDS_ShapeConverter> RCDTMesherBoxTest::converter_;
SurfaceMesh3D RCDTMesherBoxTest::mesh_;
BoundaryDefectReport3D RCDTMesherBoxTest::boundaryDefects_;

// ============================================================================
// 1. Completes: mesh() must not throw and must produce output
// ============================================================================

TEST_F(RCDTMesherBoxTest, Completes)
{
    EXPECT_FALSE(mesh_.nodes.empty());
    EXPECT_FALSE(mesh_.triangles.empty());
    EXPECT_FALSE(mesh_.faceTriangleIds.empty());
}

// ============================================================================
// 2. All 6 faces are covered
// ============================================================================

TEST_F(RCDTMesherBoxTest, AllSixFacesCovered)
{
    EXPECT_EQ(mesh_.faceTriangleIds.size(), 6u);
    for (const auto& [faceId, triangleIndices] : mesh_.faceTriangleIds)
        EXPECT_FALSE(triangleIndices.empty()) << "Face " << faceId << " has no triangles";
}

// ============================================================================
// 3. Every boundary edge node participates in at least one triangle
// ============================================================================

TEST_F(RCDTMesherBoxTest, AllEdgeNodesCovered)
{
    std::unordered_set<NodeId> nodesInTriangles;
    for (const auto& triangle : mesh_.triangles)
        for (const NodeId nodeId : triangle)
            nodesInTriangles.insert(nodeId);

    for (const auto& [edgeId, nodeIds] : mesh_.edgeNodeIds)
        for (const NodeId nodeId : nodeIds)
            EXPECT_TRUE(nodesInTriangles.count(nodeId))
                << "Edge node " << nodeId.value() << " on edge " << edgeId
                << " does not appear in any triangle";
}

// ============================================================================
// 4. No duplicate triangles
// ============================================================================

TEST_F(RCDTMesherBoxTest, NoDuplicateTriangles)
{
    std::set<std::array<NodeId, 3>> seen;
    for (auto triangle : mesh_.triangles)
    {
        std::sort(triangle.begin(), triangle.end());
        EXPECT_TRUE(seen.insert(triangle).second)
            << "Duplicate triangle: {" << triangle[0].value() << ", " << triangle[1].value()
            << ", " << triangle[2].value() << "}";
    }
}

// ============================================================================
// 5. Each face is triangulated as one disk: by Euler, a disk with B boundary
//    and I interior nodes has B - 2 + 2I triangles. Counts that pinned one
//    protection scheme's node placement (6 per face) said nothing about the
//    triangulation itself.
// ============================================================================

TEST_F(RCDTMesherBoxTest, EachFaceIsATriangulatedDisk)
{
    std::map<NodeId, std::set<std::string>> nodeFaces;
    for (const auto& [faceId, triangleIndices] : mesh_.faceTriangleIds)
        for (const size_t triangleIndex : triangleIndices)
            for (const NodeId nodeId : mesh_.triangles[triangleIndex])
                nodeFaces[nodeId].insert(faceId);

    for (const auto& [faceId, triangleIndices] : mesh_.faceTriangleIds)
    {
        std::set<NodeId> nodes;
        for (const size_t triangleIndex : triangleIndices)
            nodes.insert(mesh_.triangles[triangleIndex].begin(), mesh_.triangles[triangleIndex].end());
        const auto isOnAnotherFace = [&](NodeId nodeId)
        { return nodeFaces[nodeId].size() > 1; };
        const auto boundaryNodes = static_cast<size_t>(std::count_if(nodes.begin(), nodes.end(), isOnAnotherFace));
        const size_t interiorNodes = nodes.size() - boundaryNodes;
        EXPECT_EQ(triangleIndices.size(), boundaryNodes - 2 + 2 * interiorNodes)
            << "Face " << faceId << ": " << triangleIndices.size() << " triangles, " << boundaryNodes
            << " boundary and " << interiorNodes << " interior nodes";
    }
}

// ============================================================================
// 6. No degenerate (zero-area) triangles
// ============================================================================

TEST_F(RCDTMesherBoxTest, NoDegenerateTriangles)
{
    for (const auto& triangle : mesh_.triangles)
    {
        const Point3D& a = mesh_.nodes[triangle[0].value()];
        const Point3D& b = mesh_.nodes[triangle[1].value()];
        const Point3D& c = mesh_.nodes[triangle[2].value()];
        const double area = 0.5 * (b - a).cross(c - a).norm();
        EXPECT_GT(area, 1e-10)
            << "Degenerate triangle: {" << triangle[0].value() << ", " << triangle[1].value()
            << ", " << triangle[2].value() << "} area=" << area;
    }
}

// ============================================================================
// 7. The mesh is a closed 2-manifold
// ============================================================================

TEST_F(RCDTMesherBoxTest, IsAClosedTwoManifold)
{
    // A box is topologically a sphere: chi == 2, every edge on exactly 2
    // triangles. Both are asserted because neither subsumes the other -- the
    // per-edge count localises a defect, while the Euler characteristic is a
    // global sum that a hole and a duplicated triangle cancel out of exactly.
    //
    // Exactly 2 is right for this model specifically: a box has no junction
    // where three surfaces meet. The mesher's general invariant reads the
    // expected count off the CAD topology -- see
    // RestrictedFaceAudit::findNonManifoldEdges().
    const auto topology = TestSupport::computeSurfaceMeshTopology(mesh_);

    const auto defectiveEdges = topology.edgesNotSharedBy(2);
    EXPECT_TRUE(defectiveEdges.empty())
        << defectiveEdges.size() << " edge(s) not shared by exactly 2 triangles:"
        << topology.describe(defectiveEdges);

    EXPECT_EQ(topology.eulerCharacteristic(), 2)
        << "V=" << topology.vertices.size() << " E=" << topology.trianglesPerEdge.size()
        << " F=" << topology.triangleCount;
}

// ============================================================================
// 8. A clean boundary reports no defects
// ============================================================================

TEST_F(RCDTMesherBoxTest, ReportsNoBoundaryDefects)
{
    EXPECT_TRUE(boundaryDefects_.isClean());
}

// ============================================================================
// RCDTMesherBoxVolumeTest
//
// End-to-end test: mesh a unit box's interior using RCDTMesher::meshVolume().
//
// Checks:
//   1. meshVolume() completes without throwing and produces non-empty output
//   2. Every tetrahedron's 4 node IDs are distinct and valid (in-range)
//   3. Every tetrahedron has positive (non-inverted, non-degenerate) volume
//   4. Every boundary triangle's nodes appear in at least one tetrahedron
// ============================================================================

class RCDTMesherBoxVolumeTest : public ::testing::Test
{
protected:
    static constexpr double SIZE = 1.0;
    static constexpr int SEGMENTS_PER_EDGE = 2;

    static void SetUpTestSuite()
    {
        shape_ = BRepPrimAPI_MakeBox(SIZE, SIZE, SIZE).Shape();

        converter_ = std::make_unique<Readers::TopoDS_ShapeConverter>(shape_);

        Geometry3D::DiscretizationSettings3D discretizationSettings(SEGMENTS_PER_EDGE, std::nullopt);

        RCDTMesher mesher(converter_->getGeometryCollection(),
                          converter_->getTopology(),
                          discretizationSettings);

        mesher.meshVolume();
        mesh_ = *mesher.getVolumeMesh();
        boundaryDefects_ = *mesher.getBoundaryDefects();
    }

    static void TearDownTestSuite()
    {
        converter_.reset();
    }

    static TopoDS_Shape shape_;
    static std::unique_ptr<Readers::TopoDS_ShapeConverter> converter_;
    static VolumeMesh3D mesh_;
    static BoundaryDefectReport3D boundaryDefects_;
};

TopoDS_Shape RCDTMesherBoxVolumeTest::shape_;
std::unique_ptr<Readers::TopoDS_ShapeConverter> RCDTMesherBoxVolumeTest::converter_;
VolumeMesh3D RCDTMesherBoxVolumeTest::mesh_;
BoundaryDefectReport3D RCDTMesherBoxVolumeTest::boundaryDefects_;

TEST_F(RCDTMesherBoxVolumeTest, Completes)
{
    EXPECT_FALSE(mesh_.nodes.empty());
    EXPECT_FALSE(mesh_.tetrahedra.empty());
    EXPECT_FALSE(mesh_.boundaryTriangles.empty());
    EXPECT_FALSE(mesh_.boundaryFaceTriangleIds.empty());
}

TEST_F(RCDTMesherBoxVolumeTest, ReportsNoBoundaryDefects)
{
    EXPECT_TRUE(boundaryDefects_.isClean());
}

TEST_F(RCDTMesherBoxVolumeTest, TetrahedraHaveDistinctValidNodeIds)
{
    for (const auto& tet : mesh_.tetrahedra)
    {
        std::set<NodeId> distinctNodes(tet.begin(), tet.end());
        EXPECT_EQ(distinctNodes.size(), 4u)
            << "Tetrahedron {" << tet[0].value() << ", " << tet[1].value() << ", " << tet[2].value() << ", " << tet[3].value()
            << "} does not have 4 distinct node IDs";

        for (const NodeId nodeId : tet)
            EXPECT_LT(nodeId.value(), mesh_.nodes.size())
                << "Tetrahedron references out-of-range node " << nodeId.value();
    }
}

TEST_F(RCDTMesherBoxVolumeTest, TetrahedraHavePositiveVolume)
{
    for (const auto& tet : mesh_.tetrahedra)
    {
        const Point3D& p0 = mesh_.nodes[tet[0].value()];
        const Point3D& p1 = mesh_.nodes[tet[1].value()];
        const Point3D& p2 = mesh_.nodes[tet[2].value()];
        const Point3D& p3 = mesh_.nodes[tet[3].value()];
        const double signedVolume = (p1 - p0).dot((p2 - p0).cross(p3 - p0)) / 6.0;
        EXPECT_GT(signedVolume, 1e-10)
            << "Tetrahedron {" << tet[0].value() << ", " << tet[1].value() << ", " << tet[2].value() << ", " << tet[3].value()
            << "} is degenerate or inverted (signed volume=" << signedVolume << ")";
    }
}

TEST_F(RCDTMesherBoxVolumeTest, BoundaryTriangleNodesAppearInSomeTetrahedron)
{
    std::unordered_set<NodeId> nodesInTetrahedra;
    for (const auto& tet : mesh_.tetrahedra)
        for (const NodeId nodeId : tet)
            nodesInTetrahedra.insert(nodeId);

    for (const auto& triangle : mesh_.boundaryTriangles)
        for (const NodeId nodeId : triangle)
            EXPECT_TRUE(nodesInTetrahedra.count(nodeId))
                << "Boundary triangle node " << nodeId.value() << " does not appear in any tetrahedron";
}

// ============================================================================
// RCDTMesherVolumeWithHoleInBoundaryTest
//
// A volume mesh must not be returned while the restricted boundary still has a
// hole. AmbientTetrahedronRemover's flood fill crosses every face that is not
// restricted, so a hole lets it walk into the solid and delete tetrahedra that
// belong to the model -- OPE-185's empty BoxWithHole mesh.
//
// An unrefined sphere always has holes: its only curve is a seam along half a
// meridian, so every initial point lies in that meridian's plane, and no closed
// surface can be made of triangles that all lie in one plane.
// ============================================================================

TEST(RCDTMesherVolumeWithHoleInBoundaryTest, Throws)
{
    Readers::TopoDS_ShapeConverter converter(BRepPrimAPI_MakeSphere(gp_Pnt(0.0, 0.0, 0.0), 4.0).Shape());

    SurfaceMesh3DQualitySettings qualitySettings;
    qualitySettings.maxRefinementIterations = 0;
    RCDTMesher mesher(converter.getGeometryCollection(),
                      converter.getTopology(),
                      Geometry3D::DiscretizationSettings3D(2, std::nullopt),
                      qualitySettings);

    EXPECT_THROW(mesher.meshVolume(), OpenLoom::MeshException);

    // The refusal keeps its report, so the caller can see where the holes are.
    // No mesh was produced, so no defect carries node IDs.
    EXPECT_EQ(mesher.getVolumeMesh(), nullptr);
    auto boundaryDefects = mesher.getBoundaryDefects();
    ASSERT_NE(boundaryDefects, nullptr);
    EXPECT_TRUE(std::any_of(boundaryDefects->defects.begin(), boundaryDefects->defects.end(),
                            [](const BoundaryDefect3D& defect)
                            { return defect.kind == BoundaryDefectKind3D::MissingFace; }));
    for (auto& defect : boundaryDefects->defects)
        EXPECT_FALSE(defect.nodeIds.has_value());
}

// ============================================================================
// RCDTMesherSurfaceWithHoleInBoundaryTest
//
// meshSurface() does not refuse a boundary with holes, but it must not pass it
// off as clean either: the same unrefined sphere comes back with its missing
// faces reported against the mesh the caller holds.
// ============================================================================

TEST(RCDTMesherSurfaceWithHoleInBoundaryTest, ReportsMissingFaces)
{
    Readers::TopoDS_ShapeConverter converter(BRepPrimAPI_MakeSphere(gp_Pnt(0.0, 0.0, 0.0), 4.0).Shape());

    SurfaceMesh3DQualitySettings qualitySettings;
    qualitySettings.maxRefinementIterations = 0;
    RCDTMesher mesher(converter.getGeometryCollection(),
                      converter.getTopology(),
                      Geometry3D::DiscretizationSettings3D(2, std::nullopt),
                      qualitySettings);

    mesher.meshSurface();

    auto& mesh = *mesher.getSurfaceMesh();
    auto boundaryDefects = mesher.getBoundaryDefects();
    ASSERT_NE(boundaryDefects, nullptr);
    EXPECT_TRUE(std::any_of(boundaryDefects->defects.begin(), boundaryDefects->defects.end(),
                            [](const BoundaryDefect3D& defect)
                            { return defect.kind == BoundaryDefectKind3D::MissingFace; }));
    for (auto& defect : boundaryDefects->defects)
    {
        ASSERT_TRUE(defect.nodeIds.has_value());
        for (size_t end = 0; end < 2; ++end)
        {
            auto nodeId = (*defect.nodeIds)[end];
            ASSERT_LT(nodeId.value(), mesh.nodes.size());
            EXPECT_EQ(defect.endpoints[end], mesh.nodes[nodeId.value()]);
        }
    }
}

// ============================================================================
// RCDTMesherUnmeshedSurfaceTest
//
// A surface that gets no triangle and shares no curve with a meshed one leaves
// no edge defect behind. The sphere is lost because it is far below the
// default minimum feature width, which follows from the whole model's size.
// ============================================================================

namespace
{

TopoDS_Shape buildTinySphere()
{
    return BRepPrimAPI_MakeSphere(gp_Pnt(20.0, 5.0, 5.0), 0.01).Shape();
}

TopoDS_Shape buildBoxWithTinySphereBeside()
{
    TopoDS_Compound compound;
    BRep_Builder builder;
    builder.MakeCompound(compound);
    builder.Add(compound, BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shape());
    builder.Add(compound, buildTinySphere());
    return compound;
}

// The mesh covers the box's six faces, and the report names the sphere's.
void expectOnlySphereUnmeshed(const std::map<std::string, std::vector<std::size_t>>& faceTriangleIds,
                              const BoundaryDefectReport3D& report)
{
    EXPECT_EQ(faceTriangleIds.size(), 6u);
    ASSERT_EQ(report.unmeshedSurfaceIds.size(), 1u);
    EXPECT_FALSE(faceTriangleIds.contains(report.unmeshedSurfaceIds[0]));
    EXPECT_FALSE(report.isClean());
}

} // namespace

TEST(RCDTMesherUnmeshedSurfaceTest, SurfaceMeshReportsTheSurfaceItLost)
{
    Readers::TopoDS_ShapeConverter converter(buildBoxWithTinySphereBeside());
    RCDTMesher mesher(converter.getGeometryCollection(), converter.getTopology(),
                      Geometry3D::DiscretizationSettings3D(2, std::nullopt));

    mesher.meshSurface();

    ASSERT_NE(mesher.getSurfaceMesh(), nullptr);
    expectOnlySphereUnmeshed(mesher.getSurfaceMesh()->faceTriangleIds, *mesher.getBoundaryDefects());
}

TEST(RCDTMesherUnmeshedSurfaceTest, VolumeMeshReportsTheSurfaceItLost)
{
    Readers::TopoDS_ShapeConverter converter(buildBoxWithTinySphereBeside());
    RCDTMesher mesher(converter.getGeometryCollection(), converter.getTopology(),
                      Geometry3D::DiscretizationSettings3D(2, std::nullopt));

    mesher.meshVolume();

    ASSERT_NE(mesher.getVolumeMesh(), nullptr);
    EXPECT_FALSE(mesher.getVolumeMesh()->tetrahedra.empty());
    expectOnlySphereUnmeshed(mesher.getVolumeMesh()->boundaryFaceTriangleIds, *mesher.getBoundaryDefects());
}

namespace
{

// The error code run throws a MeshException with; nothing when it returns.
std::optional<OpenLoom::MeshException::ErrorCode> thrownErrorCode(const std::function<void()>& run)
{
    try
    {
        run();
    }
    catch (const OpenLoom::MeshException& exception)
    {
        return exception.code();
    }
    return std::nullopt;
}

// Protecting balls larger than the sphere leave nothing of it to mesh.
RCDTMesher buildMesherLosingTheSphere(const Readers::TopoDS_ShapeConverter& sphere)
{
    SurfaceMesh3DQualitySettings qualitySettings;
    qualitySettings.minimumFeatureWidth = 5.0;
    return RCDTMesher(sphere.getGeometryCollection(), sphere.getTopology(),
                      Geometry3D::DiscretizationSettings3D(std::nullopt, std::numbers::pi / 8.0), qualitySettings);
}

} // namespace

TEST(RCDTMesherUnmeshedSurfaceTest, EmptySurfaceMeshIsRefused)
{
    Readers::TopoDS_ShapeConverter converter(BRepPrimAPI_MakeSphere(1.0).Shape());
    auto mesher = buildMesherLosingTheSphere(converter);

    EXPECT_EQ(thrownErrorCode([&] { mesher.meshSurface(); }), OpenLoom::MeshException::ErrorCode::GENERATION_FAILED);

    EXPECT_EQ(mesher.getSurfaceMesh(), nullptr);
    ASSERT_NE(mesher.getBoundaryDefects(), nullptr);
    EXPECT_EQ(mesher.getBoundaryDefects()->unmeshedSurfaceIds, converter.getTopology().getAllSurfaceIds());
}

TEST(RCDTMesherUnmeshedSurfaceTest, EmptyVolumeMeshIsRefused)
{
    Readers::TopoDS_ShapeConverter converter(BRepPrimAPI_MakeSphere(1.0).Shape());
    auto mesher = buildMesherLosingTheSphere(converter);

    EXPECT_EQ(thrownErrorCode([&] { mesher.meshVolume(); }), OpenLoom::MeshException::ErrorCode::GENERATION_FAILED);

    EXPECT_EQ(mesher.getVolumeMesh(), nullptr);
    ASSERT_NE(mesher.getBoundaryDefects(), nullptr);
    EXPECT_EQ(mesher.getBoundaryDefects()->unmeshedSurfaceIds, converter.getTopology().getAllSurfaceIds());
}

// The loose face is meshed, so the boundary is not empty and has no hole, but
// with the sphere lost it encloses nothing.
TEST(RCDTMesherUnmeshedSurfaceTest, VolumeMeshWithoutTetrahedraIsRefused)
{
    TopoDS_Compound tinySphereBesideLooseFace;
    BRep_Builder builder;
    builder.MakeCompound(tinySphereBesideLooseFace);
    builder.Add(tinySphereBesideLooseFace, buildTinySphere());
    builder.Add(tinySphereBesideLooseFace, BRepBuilderAPI_MakeFace(gp_Pln(), 0.0, 10.0, 0.0, 10.0).Shape());
    Readers::TopoDS_ShapeConverter converter(tinySphereBesideLooseFace);
    RCDTMesher mesher(converter.getGeometryCollection(), converter.getTopology(),
                      Geometry3D::DiscretizationSettings3D(2, std::nullopt));

    EXPECT_EQ(thrownErrorCode([&] { mesher.meshVolume(); }), OpenLoom::MeshException::ErrorCode::GENERATION_FAILED);

    EXPECT_EQ(mesher.getVolumeMesh(), nullptr);
    EXPECT_EQ(mesher.getSurfaceMesh(), nullptr);
    ASSERT_NE(mesher.getBoundaryDefects(), nullptr);
    EXPECT_EQ(mesher.getBoundaryDefects()->unmeshedSurfaceIds.size(), 1u);
}

// ============================================================================
// SurfaceMesher3D / VolumeMesher3D forward the report
// ============================================================================

TEST(SurfaceMesher3DBoundaryDefectsTest, NullBeforeMeshingAndReportedAfter)
{
    const Readers::TopoDS_ShapeConverter converter(BRepPrimAPI_MakeBox(1.0, 1.0, 1.0).Shape());
    SurfaceMesher3D mesher(converter.getGeometryCollection(), converter.getTopology(),
                           Geometry3D::DiscretizationSettings3D(2, std::nullopt));

    EXPECT_EQ(mesher.getBoundaryDefects(), nullptr);
    mesher.mesh();
    ASSERT_NE(mesher.getBoundaryDefects(), nullptr);
    EXPECT_TRUE(mesher.getBoundaryDefects()->isClean());
}

TEST(VolumeMesher3DBoundaryDefectsTest, NullBeforeMeshingAndReportedAfter)
{
    const Readers::TopoDS_ShapeConverter converter(BRepPrimAPI_MakeBox(1.0, 1.0, 1.0).Shape());
    VolumeMesher3D mesher(converter.getGeometryCollection(), converter.getTopology(),
                          Geometry3D::DiscretizationSettings3D(2, std::nullopt));

    EXPECT_EQ(mesher.getBoundaryDefects(), nullptr);
    mesher.mesh();
    ASSERT_NE(mesher.getBoundaryDefects(), nullptr);
    EXPECT_TRUE(mesher.getBoundaryDefects()->isClean());
}

// ============================================================================
// RCDTMesherSettingsTest
//
// An explicit minimumEdgeLength must be finite and strictly positive. Zero is
// not "no floor": the tessellation oracle is sized by it and builds nothing
// for a size <= 0. Leaving the setting unset is how to get a derived floor.
// ============================================================================

TEST(RCDTMesherSettingsTest, NonPositiveOrNonFiniteMinimumEdgeLength_Throws)
{
    const Readers::TopoDS_ShapeConverter converter(BRepPrimAPI_MakeBox(1.0, 1.0, 1.0).Shape());

    for (const double minimumEdgeLength : {0.0, -0.1, std::numeric_limits<double>::infinity(),
                                           std::numeric_limits<double>::quiet_NaN()})
    {
        SurfaceMesh3DQualitySettings qualitySettings;
        qualitySettings.minimumEdgeLength = minimumEdgeLength;

        EXPECT_THROW(RCDTMesher(converter.getGeometryCollection(), converter.getTopology(), {}, qualitySettings),
                     OpenLoom::MeshException)
            << "minimumEdgeLength = " << minimumEdgeLength;
    }
}

TEST(RCDTMesherSettingsTest, NegativeOrNonFiniteChordTolerance_Throws)
{
    Readers::TopoDS_ShapeConverter converter(BRepPrimAPI_MakeBox(1.0, 1.0, 1.0).Shape());

    for (auto tolerance : {-1.0, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
    {
        SurfaceMesh3DQualitySettings qualitySettings;
        qualitySettings.chordDeviationTolerance = tolerance;

        EXPECT_THROW(RCDTMesher(converter.getGeometryCollection(), converter.getTopology(), {}, qualitySettings),
                     OpenLoom::MeshException)
            << "chordDeviationTolerance = " << tolerance;
    }
}

// A tolerance of 0 turns the check off. Read as a bound, it flagged every pair
// of balls on a curved edge and shrank them to the minimum size.
TEST(RCDTMesherSettingsTest, ZeroChordToleranceDisablesTheCheck)
{
    constexpr double TOLERANCE_NOTHING_EXCEEDS = 1e6;
    Readers::TopoDS_ShapeConverter converter(BRepPrimAPI_MakeCylinder(3.0, 8.0).Shape());

    auto countCurveNodes = [&](double tolerance)
    {
        SurfaceMesh3DQualitySettings qualitySettings;
        qualitySettings.chordDeviationTolerance = tolerance;
        RCDTMesher mesher(converter.getGeometryCollection(), converter.getTopology(),
                          Geometry3D::DiscretizationSettings3D(std::nullopt, std::numbers::pi / 8.0), qualitySettings);
        mesher.meshSurface();
        std::size_t count = 0;
        for (auto& [edgeId, nodeIds] : mesher.getSurfaceMesh()->edgeNodeIds)
            count += nodeIds.size();
        return count;
    };

    EXPECT_EQ(countCurveNodes(0.0), countCurveNodes(TOLERANCE_NOTHING_EXCEEDS));
}
