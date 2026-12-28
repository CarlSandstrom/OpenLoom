#include <algorithm>
#include <array>
#include <cmath>
#include <gtest/gtest.h>
#include <map>
#include <memory>
#include <numbers>
#include <set>
#include <vector>

#include "Common/Exceptions/MeshException.h"
#include "Common/Types.h"
#include "Meshing/Connectivity/FaceKey.h"
#include "Meshing/Core/3D/General/MeshOperations3D.h"
#include "Meshing/Core/3D/General/RegularPredicates3D.h"
#include "Meshing/Core/3D/General/RobustPredicates3D.h"
#include "Meshing/Data/3D/MeshData3D.h"
#include "Meshing/Data/3D/MeshMutator3D.h"
#include "Meshing/Data/3D/Node3D.h"
#include "Meshing/Data/3D/TetrahedronElement.h"
#include "Meshing/Data/Base/MeshConnectivity.h"
#include "Meshing/Data/CurveSegmentManager.h"

using namespace Meshing;

namespace
{
constexpr double TOLERANCE = 1e-9;

struct WeightedPoint
{
    Point3D position;
    double weight;
};

std::vector<WeightedPoint> pointsWithManyTies();
std::vector<Point3D> positionsOf(const std::vector<WeightedPoint>& points);
bool contains(const std::array<Point3D, 4>& corners, const Point3D& point);
std::set<ElementId> conflictRegionByFullScan(const MeshData3D& meshData, const WeightedPoint& point);

} // namespace

class MeshOperations3DTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        connectivity_ = std::make_unique<MeshConnectivity>(meshData_);
        mutator_ = std::make_unique<MeshMutator3D>(meshData_);
        mutator_->setConnectivity(connectivity_.get());
    }

    NodeId addNode(double x, double y, double z)
    {
        return mutator_->addNode(Point3D(x, y, z));
    }

    ElementId addTetrahedron(NodeId n0, NodeId n1, NodeId n2, NodeId n3)
    {
        auto tet = std::make_unique<TetrahedronElement>(
            std::array<NodeId, 4>{n0, n1, n2, n3});
        return mutator_->addElement(std::move(tet));
    }

    MeshData3D meshData_;
    std::unique_ptr<MeshConnectivity> connectivity_;
    std::unique_ptr<MeshMutator3D> mutator_;
};

// ============================================================================
// Find Conflicting Tetrahedra Tests
// ============================================================================

TEST_F(MeshOperations3DTest, FindConflictingTetrahedraFindsContainingTet)
{
    // Create a simple tetrahedron
    NodeId n0 = addNode(0.0, 0.0, 0.0);
    NodeId n1 = addNode(2.0, 0.0, 0.0);
    NodeId n2 = addNode(1.0, 2.0, 0.0);
    NodeId n3 = addNode(1.0, 0.5, 2.0);

    addTetrahedron(n0, n1, n2, n3);

    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);

    // Point inside the tetrahedron should be in its circumsphere
    Point3D centroid(1.0, 0.625, 0.5);
    auto conflicting = operations.getQueries().findConflictingTetrahedra(centroid);

    EXPECT_EQ(conflicting.size(), 1);
}

TEST_F(MeshOperations3DTest, FindConflictingTetrahedraReturnsEmptyForFarPoint)
{
    // Create a simple tetrahedron at origin
    NodeId n0 = addNode(0.0, 0.0, 0.0);
    NodeId n1 = addNode(1.0, 0.0, 0.0);
    NodeId n2 = addNode(0.5, 1.0, 0.0);
    NodeId n3 = addNode(0.5, 0.5, 1.0);

    addTetrahedron(n0, n1, n2, n3);

    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);

    // Point far from tetrahedron
    Point3D farPoint(100.0, 100.0, 100.0);
    auto conflicting = operations.getQueries().findConflictingTetrahedra(farPoint);

    EXPECT_TRUE(conflicting.empty());
}

TEST_F(MeshOperations3DTest, FindConflictingTetrahedraMultipleTets)
{
    // Create two adjacent tetrahedra sharing a face
    NodeId n0 = addNode(0.0, 0.0, 0.0);
    NodeId n1 = addNode(2.0, 0.0, 0.0);
    NodeId n2 = addNode(1.0, 2.0, 0.0);
    NodeId n3 = addNode(1.0, 0.5, 2.0);
    NodeId n4 = addNode(1.0, 0.5, -2.0);

    addTetrahedron(n0, n1, n2, n3); // Above XY plane
    addTetrahedron(n0, n1, n2, n4); // Below XY plane

    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);

    // Point at the shared face centroid - might conflict with both
    Point3D sharedFaceCentroid(1.0, 0.67, 0.0);
    auto conflicting = operations.getQueries().findConflictingTetrahedra(sharedFaceCentroid);

    // Should find at least one tetrahedron
    EXPECT_GE(conflicting.size(), 1);
}

// A tetrahedron can conflict with a point without being connected to the
// tetrahedra around it: B's vertices lie on a sphere of radius 4 about the
// origin, so its circumsphere contains the origin, yet B shares nothing with
// A, which contains it. On Flanged_Housing.step exact ties made such stray
// pieces, and the pinched cavity they formed broke the triangulation
// (OPE-251). They are not part of the point's conflict region.
TEST_F(MeshOperations3DTest, FindConflictingTetrahedraIgnoresConflictsNotConnectedToThePoint)
{
    auto containing = addTetrahedron(addNode(1.0, 1.0, 1.0), addNode(1.0, -1.0, -1.0), addNode(-1.0, 1.0, -1.0),
                                     addNode(-1.0, -1.0, 1.0));
    const double diagonal = 4.0 / std::sqrt(3.0);
    addTetrahedron(addNode(4.0, 0.0, 0.0), addNode(0.0, 4.0, 0.0), addNode(0.0, 0.0, 4.0),
                   addNode(diagonal, diagonal, diagonal));

    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);
    auto conflicting = operations.getQueries().findConflictingTetrahedra(Point3D(0.0, 0.0, 0.0));

    ASSERT_EQ(conflicting.size(), 1);
    EXPECT_EQ(conflicting.front(), containing);
}

TEST_F(MeshOperations3DTest, FindConflictingTetrahedraMatchesFullScan)
{
    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);
    auto points = pointsWithManyTies();
    operations.createBoundingTetrahedron(positionsOf(points));

    for (size_t i = 0; i < points.size(); ++i)
    {
        auto& [position, weight] = points[i];
        auto conflicting = operations.getQueries().findConflictingTetrahedra(position, weight);

        std::set<ElementId> region(conflicting.begin(), conflicting.end());
        EXPECT_EQ(region.size(), conflicting.size()) << "duplicates at point " << i;
        ASSERT_EQ(region, conflictRegionByFullScan(meshData_, points[i])) << "at point " << i;
        ASSERT_TRUE(operations.insertVertexBowyerWatson(position, {}, weight).has_value()) << "at point " << i;
    }
}

TEST_F(MeshOperations3DTest, FindConflictingTetrahedraDoesNotDependOnTheStart)
{
    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);
    auto points = pointsWithManyTies();
    operations.createBoundingTetrahedron(positionsOf(points));
    for (auto& [position, weight] : points)
        ASSERT_TRUE(operations.insertVertexBowyerWatson(position, {}, weight).has_value());

    Point3D cellCentre(2.5, 0.5, 1.5);
    Point3D cellFaceCentre(1.5, 1.5, 2.0);
    Point3D cellEdgeMidpoint(1.5, 2.0, 1.0);
    Point3D outsideTheGrid(-20.0, 1.0, 1.0);
    for (auto& query : {cellCentre, cellFaceCentre, cellEdgeMidpoint, outsideTheGrid})
    {
        auto expected = conflictRegionByFullScan(meshData_, {query, 0.0});
        ASSERT_FALSE(expected.empty());
        for (auto& [nodeId, node] : meshData_.getNodes())
        {
            auto conflicting = operations.getQueries().findConflictingTetrahedra(query, 0.0, nodeId);
            EXPECT_EQ(std::set<ElementId>(conflicting.begin(), conflicting.end()), expected)
                << "from node " << nodeId.value();
        }
    }
}

// ============================================================================
// Find Cavity Boundary Tests
// ============================================================================

TEST_F(MeshOperations3DTest, FindCavityBoundarySingleTet)
{
    // Create a single tetrahedron
    NodeId n0 = addNode(0.0, 0.0, 0.0);
    NodeId n1 = addNode(2.0, 0.0, 0.0);
    NodeId n2 = addNode(1.0, 2.0, 0.0);
    NodeId n3 = addNode(1.0, 0.5, 2.0);

    ElementId tetId = addTetrahedron(n0, n1, n2, n3);

    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);

    std::vector<ElementId> conflicting = {tetId};
    auto boundary = operations.getQueries().findCavityBoundary(conflicting);

    // A single tetrahedron has 4 faces, all on boundary
    EXPECT_EQ(boundary.size(), 4);
}

TEST_F(MeshOperations3DTest, FindCavityBoundaryTwoAdjacentTets)
{
    // Create two tetrahedra sharing one face
    NodeId n0 = addNode(0.0, 0.0, 0.0);
    NodeId n1 = addNode(2.0, 0.0, 0.0);
    NodeId n2 = addNode(1.0, 2.0, 0.0);
    NodeId n3 = addNode(1.0, 0.5, 2.0);
    NodeId n4 = addNode(1.0, 0.5, -2.0);

    ElementId tetId1 = addTetrahedron(n0, n1, n2, n3);
    ElementId tetId2 = addTetrahedron(n0, n1, n2, n4);

    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);

    std::vector<ElementId> conflicting = {tetId1, tetId2};
    auto boundary = operations.getQueries().findCavityBoundary(conflicting);

    // Two tets share one face, so boundary = 4 + 4 - 2 = 6 faces
    EXPECT_EQ(boundary.size(), 6);
}

// ============================================================================
// Bowyer-Watson Insertion Tests
// ============================================================================

TEST_F(MeshOperations3DTest, InsertVertexBowyerWatsonAddsNode)
{
    // Create MeshOperations first so it owns the mutator from the start
    // This avoids ID conflicts with the test fixture's mutator
    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);

    // Create initial tetrahedron using the operations' mutator
    NodeId n0 = operations.getMutator().addNode(Point3D(0.0, 0.0, 0.0));
    NodeId n1 = operations.getMutator().addNode(Point3D(2.0, 0.0, 0.0));
    NodeId n2 = operations.getMutator().addNode(Point3D(1.0, 2.0, 0.0));
    NodeId n3 = operations.getMutator().addNode(Point3D(1.0, 0.5, 2.0));

    auto tet = std::make_unique<TetrahedronElement>(
        std::array<NodeId, 4>{n0, n1, n2, n3});
    operations.getMutator().addElement(std::move(tet));

    size_t initialNodes = meshData_.getNodeCount();
    EXPECT_EQ(initialNodes, 4);

    // Insert point at centroid
    Point3D centroid(1.0, 0.625, 0.5);
    auto newNodeId = operations.insertVertexBowyerWatson(centroid);
    ASSERT_TRUE(newNodeId.has_value());

    // Should have one more node
    EXPECT_EQ(meshData_.getNodeCount(), initialNodes + 1);

    // Verify the new node exists and has correct coordinates
    const auto* newNode = meshData_.getNode(*newNodeId);
    ASSERT_NE(newNode, nullptr);
    EXPECT_NEAR(newNode->getCoordinates().x(), 1.0, TOLERANCE);
    EXPECT_NEAR(newNode->getCoordinates().y(), 0.625, TOLERANCE);
    EXPECT_NEAR(newNode->getCoordinates().z(), 0.5, TOLERANCE);
}

TEST_F(MeshOperations3DTest, InsertVertexBowyerWatsonCreatesNewTetrahedra)
{
    // Create initial tetrahedron
    NodeId n0 = addNode(0.0, 0.0, 0.0);
    NodeId n1 = addNode(2.0, 0.0, 0.0);
    NodeId n2 = addNode(1.0, 2.0, 0.0);
    NodeId n3 = addNode(1.0, 0.5, 2.0);

    addTetrahedron(n0, n1, n2, n3);

    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);

    // Insert point at centroid
    Point3D centroid(1.0, 0.625, 0.5);
    operations.insertVertexBowyerWatson(centroid);

    // Should have 4 tetrahedra now (one per face of original tet)
    EXPECT_EQ(meshData_.getElementCount(), 4);
}

TEST_F(MeshOperations3DTest, InsertVertexBowyerWatsonOutsideExistingMeshInsertsNothing)
{
    // Create initial tetrahedron
    NodeId n0 = addNode(0.0, 0.0, 0.0);
    NodeId n1 = addNode(1.0, 0.0, 0.0);
    NodeId n2 = addNode(0.5, 1.0, 0.0);
    NodeId n3 = addNode(0.5, 0.5, 1.0);

    addTetrahedron(n0, n1, n2, n3);

    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);

    // No tetrahedron conflicts with a point far outside the triangulation
    Point3D farPoint(100.0, 100.0, 100.0);

    EXPECT_FALSE(operations.insertVertexBowyerWatson(farPoint).has_value());
    EXPECT_EQ(meshData_.getNodeCount(), 4);
    EXPECT_EQ(meshData_.getElementCount(), 1);
}

TEST_F(MeshOperations3DTest, InsertVertexBowyerWatsonExtendsCavityThroughCoplanarFace)
{
    // Reproduces OPE-149: a coarse cylinder-like point cloud (radius 3, height 8,
    // 3 points per circle -- matching RCDTMesherCylinderTest) where the midpoint of
    // a top-circle arc lands exactly in the plane of an existing cap face. Before
    // the fix, MeshOperations3D::retriangulate() silently skipped fanning a
    // (degenerate) tetrahedron onto that coplanar face, leaving it uncovered --
    // a real gap in the tetrahedralization (confirmed during investigation via a
    // point-in-tetrahedron volume check, not just a floating-point near-miss).
    // A later fix (OPE-173) replaced the original cavity-flood-fill workaround
    // with Simulation of Simplicity in RobustPredicates3D, which resolves this
    // coplanarity (and the in-sphere conflict test around it) directly, so the
    // new vertex is never left orphaned.
    //
    // The bounding tetrahedron is intentionally kept in the mesh (mirroring how
    // RCDTMesher now defers its removal until after refinement).
    constexpr double RADIUS = 3.0;
    constexpr double HEIGHT = 8.0;

    std::vector<Point3D> points;
    for (int i = 0; i < 3; ++i)
    {
        const double angle = i * 2.0 * std::numbers::pi / 3.0;
        points.emplace_back(RADIUS * std::cos(angle), RADIUS * std::sin(angle), HEIGHT);
        points.emplace_back(RADIUS * std::cos(angle), RADIUS * std::sin(angle), 0.0);
    }

    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);
    operations.createBoundingTetrahedron(points);
    for (const auto& p : points)
    {
        operations.insertVertexBowyerWatson(p);
    }

    // Midpoint of the arc between the first two top-circle points -- lies in the
    // same plane (z = HEIGHT) as the existing top-cap faces.
    const double midAngle = std::numbers::pi / 3.0;
    const Point3D midpoint(RADIUS * std::cos(midAngle), RADIUS * std::sin(midAngle), HEIGHT);

    auto insertedNodeId = operations.insertVertexBowyerWatson(midpoint);
    ASSERT_TRUE(insertedNodeId.has_value());
    NodeId midNodeId = *insertedNodeId;

    bool participatesInATet = false;
    for (const auto& [tetId, element] : meshData_.getElements())
    {
        const auto* tet = dynamic_cast<const TetrahedronElement*>(element.get());
        if (!tet)
            continue;
        const auto& ids = tet->getNodeIds();
        if (std::find(ids.begin(), ids.end(), midNodeId) != ids.end())
        {
            participatesInATet = true;
            break;
        }
    }
    EXPECT_TRUE(participatesInATet) << "Inserted vertex is not part of any tetrahedron -- "
                                       "the coplanar cavity boundary face was left uncovered";
}

// ============================================================================
// Edge Case Tests
// ============================================================================

TEST_F(MeshOperations3DTest, FindConflictingTetrahedraEmptyMesh)
{
    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);

    Point3D anyPoint(1.0, 1.0, 1.0);
    auto conflicting = operations.getQueries().findConflictingTetrahedra(anyPoint);

    EXPECT_TRUE(conflicting.empty());
}

TEST_F(MeshOperations3DTest, FindCavityBoundaryEmptyList)
{
    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);

    std::vector<ElementId> empty;
    auto boundary = operations.getQueries().findCavityBoundary(empty);

    EXPECT_TRUE(boundary.empty());
}

TEST_F(MeshOperations3DTest, InsertVertexBowyerWatsonEmptyMeshInsertsNothing)
{
    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);

    // An empty mesh has no tetrahedron to conflict with
    Point3D point(1.0, 1.0, 1.0);

    EXPECT_FALSE(operations.insertVertexBowyerWatson(point).has_value());
    EXPECT_EQ(meshData_.getNodeCount(), 0);
}

// ============================================================================
// Create Bounding Tetrahedron Tests
// ============================================================================

TEST_F(MeshOperations3DTest, CreateBoundingTetrahedronCreatesValidTet)
{
    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);

    std::vector<Point3D> points = {
        Point3D(0.0, 0.0, 0.0),
        Point3D(1.0, 0.0, 0.0),
        Point3D(0.0, 1.0, 0.0),
        Point3D(0.0, 0.0, 1.0)};

    auto boundingIds = operations.createBoundingTetrahedron(points);

    // Should have 4 nodes and 1 element
    EXPECT_EQ(meshData_.getNodeCount(), 4);
    EXPECT_EQ(meshData_.getElementCount(), 1);

    // All 4 bounding node IDs should be valid
    for (NodeId id : boundingIds)
    {
        EXPECT_NE(meshData_.getNode(id), nullptr);
    }
}

TEST_F(MeshOperations3DTest, CreateBoundingTetrahedronContainsAllPoints)
{
    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);

    std::vector<Point3D> points = {
        Point3D(1.0, 2.0, 3.0),
        Point3D(4.0, 5.0, 6.0),
        Point3D(-1.0, -2.0, -3.0),
        Point3D(2.0, 1.0, 0.5)};

    auto boundingIds = operations.createBoundingTetrahedron(points);

    // Get the bounding tetrahedron vertices
    Point3D v0 = meshData_.getNode(boundingIds[0])->getCoordinates();
    Point3D v1 = meshData_.getNode(boundingIds[1])->getCoordinates();
    Point3D v2 = meshData_.getNode(boundingIds[2])->getCoordinates();
    Point3D v3 = meshData_.getNode(boundingIds[3])->getCoordinates();

    // Verify bounding box of bounding tet contains all input points
    double minX = std::min({v0.x(), v1.x(), v2.x(), v3.x()});
    double maxX = std::max({v0.x(), v1.x(), v2.x(), v3.x()});
    double minY = std::min({v0.y(), v1.y(), v2.y(), v3.y()});
    double maxY = std::max({v0.y(), v1.y(), v2.y(), v3.y()});
    double minZ = std::min({v0.z(), v1.z(), v2.z(), v3.z()});
    double maxZ = std::max({v0.z(), v1.z(), v2.z(), v3.z()});

    for (const auto& p : points)
    {
        EXPECT_LT(p.x(), maxX);
        EXPECT_GT(p.x(), minX);
        EXPECT_LT(p.y(), maxY);
        EXPECT_GT(p.y(), minY);
        EXPECT_LT(p.z(), maxZ);
        EXPECT_GT(p.z(), minZ);
    }
}

TEST_F(MeshOperations3DTest, CreateBoundingTetrahedronHandlesEmptyInput)
{
    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);

    std::vector<Point3D> emptyPoints;

    // Should throw on empty input (programming error)
    EXPECT_THROW(operations.createBoundingTetrahedron(emptyPoints), OpenLoom::MeshException);
}

TEST_F(MeshOperations3DTest, CreateBoundingTetrahedronHandlesSinglePoint)
{
    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);

    std::vector<Point3D> points = {Point3D(5.0, 5.0, 5.0)};

    auto boundingIds = operations.createBoundingTetrahedron(points);

    // Should still create valid bounding tetrahedron
    EXPECT_EQ(meshData_.getNodeCount(), 4);
    EXPECT_EQ(meshData_.getElementCount(), 1);
}

// ============================================================================
// Face Adjacency Tests
// ============================================================================

TEST_F(MeshOperations3DTest, FindTetrahedraWithFaceReturnsCorrectTets)
{
    NodeId n0 = addNode(0.0, 0.0, 0.0);
    NodeId n1 = addNode(2.0, 0.0, 0.0);
    NodeId n2 = addNode(1.0, 2.0, 0.0);
    NodeId n3 = addNode(1.0, 0.5, 2.0);
    NodeId n4 = addNode(1.0, 0.5, -2.0);

    addTetrahedron(n0, n1, n2, n3); // Tet above
    addTetrahedron(n0, n1, n2, n4); // Tet below

    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);

    // Face n0-n1-n2 is shared by both tetrahedra
    auto tets = operations.getQueries().findTetrahedraWithFace(n0, n1, n2);
    EXPECT_EQ(tets.size(), 2);

    // Face n0-n1-n3 is only in the first tetrahedron
    tets = operations.getQueries().findTetrahedraWithFace(n0, n1, n3);
    EXPECT_EQ(tets.size(), 1);

    // Face n0-n1-n4 is only in the second tetrahedron
    tets = operations.getQueries().findTetrahedraWithFace(n0, n1, n4);
    EXPECT_EQ(tets.size(), 1);
}

TEST_F(MeshOperations3DTest, FindOppositeVertexReturnsCorrectNode)
{
    NodeId n0 = addNode(0.0, 0.0, 0.0);
    NodeId n1 = addNode(1.0, 0.0, 0.0);
    NodeId n2 = addNode(0.5, 1.0, 0.0);
    NodeId n3 = addNode(0.5, 0.5, 1.0);
    ElementId tetId = addTetrahedron(n0, n1, n2, n3);

    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);

    // n3 is opposite to face n0-n1-n2
    EXPECT_EQ(operations.getQueries().findOppositeVertex(tetId, n0, n1, n2), n3);

    // n0 is opposite to face n1-n2-n3
    EXPECT_EQ(operations.getQueries().findOppositeVertex(tetId, n1, n2, n3), n0);

    // n1 is opposite to face n0-n2-n3
    EXPECT_EQ(operations.getQueries().findOppositeVertex(tetId, n0, n2, n3), n1);

    // n2 is opposite to face n0-n1-n3
    EXPECT_EQ(operations.getQueries().findOppositeVertex(tetId, n0, n1, n3), n2);
}

TEST_F(MeshOperations3DTest, FindOppositeVertexInvalidTetReturnsSizeMax)
{
    NodeId n0 = addNode(0.0, 0.0, 0.0);
    NodeId n1 = addNode(1.0, 0.0, 0.0);
    NodeId n2 = addNode(0.5, 1.0, 0.0);
    NodeId n3 = addNode(0.5, 0.5, 1.0);
    addTetrahedron(n0, n1, n2, n3);

    MeshOperations3D operations(meshData_, *mutator_, *connectivity_);

    // Invalid tetrahedron ID
    EXPECT_EQ(operations.getQueries().findOppositeVertex(ElementId{9999}, n0, n1, n2), std::nullopt);
}

namespace
{

/// A grid, whose cells are cospherical and whose later points lie on faces and
/// edges of the triangulation of the earlier ones, then two of its cell centres
/// and a circle below and above it. Every third point is weighted.
std::vector<WeightedPoint> pointsWithManyTies()
{
    constexpr int GRID_SIZE = 4;
    constexpr int CIRCLE_POINTS = 12;
    constexpr double CIRCLE_RADIUS = 2.0;
    constexpr double WEIGHT = 0.04;

    std::vector<Point3D> positions;
    for (int x = 0; x < GRID_SIZE; ++x)
        for (int y = 0; y < GRID_SIZE; ++y)
            for (int z = 0; z < GRID_SIZE; ++z)
                positions.emplace_back(x, y, z);
    positions.emplace_back(0.5, 0.5, 0.5);
    positions.emplace_back(1.5, 1.5, 1.5);
    for (double height : {-1.0, 4.0})
        for (int i = 0; i < CIRCLE_POINTS; ++i)
        {
            auto angle = i * 2.0 * std::numbers::pi / CIRCLE_POINTS;
            positions.emplace_back(1.5 + CIRCLE_RADIUS * std::cos(angle), 1.5 + CIRCLE_RADIUS * std::sin(angle), height);
        }

    std::vector<WeightedPoint> points;
    for (size_t i = 0; i < positions.size(); ++i)
        points.push_back({positions[i], i % 3 == 0 ? WEIGHT : 0.0});
    return points;
}

std::vector<Point3D> positionsOf(const std::vector<WeightedPoint>& points)
{
    std::vector<Point3D> positions;
    for (auto& point : points)
        positions.push_back(point.position);
    return positions;
}

/// Whether point lies inside the tetrahedron or on its boundary.
bool contains(const std::array<Point3D, 4>& corners, const Point3D& point)
{
    auto orientation = RobustPredicates3D::orientationSign(corners[0], corners[1], corners[2], corners[3]);
    for (size_t i = 0; i < 4; ++i)
    {
        auto replaced = corners;
        replaced[i] = point;
        if (RobustPredicates3D::orientationSign(replaced[0], replaced[1], replaced[2], replaced[3]) == -orientation)
            return false;
    }
    return orientation != 0;
}

/// The conflict region by its definition: every tetrahedron whose orthosphere
/// contains point, reduced to those connected through shared faces to one that
/// contains point itself.
std::set<ElementId> conflictRegionByFullScan(const MeshData3D& meshData, const WeightedPoint& point)
{
    std::set<ElementId> region;
    std::map<FaceKey, std::vector<ElementId>> tetrahedraOfFace;
    for (auto& [elementId, element] : meshData.getElements())
    {
        auto& nodeIds = element->getNodeIds();
        std::array<Point3D, 4> corners;
        std::array<double, 4> weights;
        for (size_t i = 0; i < 4; ++i)
        {
            corners[i] = meshData.getNode(nodeIds[i])->getCoordinates();
            weights[i] = meshData.getNode(nodeIds[i])->getWeight();
        }
        if (!RegularPredicates3D::insidePointOrthosphere(corners[0], weights[0], corners[1], weights[1],
                                                         corners[2], weights[2], corners[3], weights[3],
                                                         point.position, point.weight))
            continue;

        if (contains(corners, point.position)) region.insert(elementId);
        for (auto& face : dynamic_cast<const TetrahedronElement&>(*element).getFaces())
            tetrahedraOfFace[FaceKey(face)].push_back(elementId);
    }

    std::vector<ElementId> pending(region.begin(), region.end());
    while (!pending.empty())
    {
        auto elementId = pending.back();
        pending.pop_back();
        for (auto& face : dynamic_cast<const TetrahedronElement&>(*meshData.getElement(elementId)).getFaces())
            for (auto neighbour : tetrahedraOfFace.at(FaceKey(face)))
                if (region.insert(neighbour).second) pending.push_back(neighbour);
    }
    return region;
}

} // namespace
