#include "Meshing/Core/3D/RCDT/WeightedDualRestriction.h"

#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Geometry/3D/Base/ISurface3D.h"
#include "Meshing/Connectivity/EdgeKey.h"
#include "Meshing/Connectivity/FaceKey.h"
#include "Meshing/Core/3D/General/MeshingContext3D.h"
#include "Meshing/Core/3D/General/SurfaceTessellation.h"
#include "Meshing/Core/3D/Volume/Delaunay3D.h"
#include "Meshing/Data/3D/MeshData3D.h"
#include "Meshing/Data/3D/MeshMutator3D.h"
#include "Meshing/Data/3D/TetrahedronElement.h"
#include "Meshing/Data/Base/MeshConnectivity.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"
#include "Topology/Topology3D.h"

#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <gp_Ax3.hxx>
#include <gp_Cylinder.hxx>

#include <array>
#include <cmath>
#include <map>
#include <memory>
#include <numbers>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include <gtest/gtest.h>

using namespace Meshing;

// ============================================================================
// WeightedDualRestrictionTest
//
// The restricted Delaunay theorem, checked on the case it is proved for: a
// dense enough sample of a smooth closed surface restricts to a triangulation
// of that surface. A sphere of radius 3 sampled by 150 points spread evenly
// (spacing about 0.9 against a local feature size of 3) is well inside that
// regime, so the restricted facets must form a closed 2-manifold of genus 0,
// and every surface Delaunay ball centre must lie on the sphere.
//
// Nothing here is tuned: no gate, no shortcut, no inside/outside test. If this
// fails, the restriction test itself is wrong.
// ============================================================================

class WeightedDualRestrictionTest : public ::testing::Test
{
protected:
    static constexpr double RADIUS = 3.0;
    static constexpr size_t SAMPLE_COUNT = 150;
    static constexpr double MINIMUM_EDGE_LENGTH = 0.1;

    static void SetUpTestSuite()
    {
        converter_ = std::make_unique<Readers::TopoDS_ShapeConverter>(BRepPrimAPI_MakeSphere(RADIUS).Shape());
        const auto& geometry = converter_->getGeometryCollection();
        const auto& topology = converter_->getTopology();
        surfaceId_ = topology.getAllSurfaceIds().front();

        // Fibonacci sphere: evenly spread, no two points coincide.
        std::vector<Point3D> points;
        std::vector<std::vector<std::string>> geometryIds;
        const double goldenAngle = std::numbers::pi * (3.0 - std::sqrt(5.0));
        for (size_t i = 0; i < SAMPLE_COUNT; ++i)
        {
            const double z = 1.0 - 2.0 * (static_cast<double>(i) + 0.5) / static_cast<double>(SAMPLE_COUNT);
            const double ring = std::sqrt(1.0 - z * z);
            const double angle = goldenAngle * static_cast<double>(i);
            points.emplace_back(RADIUS * ring * std::cos(angle), RADIUS * ring * std::sin(angle), RADIUS * z);
            geometryIds.push_back({surfaceId_});
        }

        context_ = std::make_unique<MeshingContext3D>(geometry, topology);
        Delaunay3D::triangulate(context_->getOperations(), points, geometryIds);

        const auto& meshData = context_->getMeshData();
        const MeshConnectivity connectivity(meshData);
        const WeightedDualRestriction restriction(geometry, topology, MINIMUM_EDGE_LENGTH);

        std::set<FaceKey> seen;
        for (const auto& [elementId, element] : meshData.getElements())
        {
            const auto* tetrahedron = dynamic_cast<const TetrahedronElement*>(element.get());
            if (!tetrahedron)
                continue;
            for (const auto& faceNodes : tetrahedron->getFaces())
            {
                const FaceKey face(faceNodes);
                if (!seen.insert(face).second)
                    continue;
                if (const auto facet = restriction.restrict(face, meshData, connectivity))
                    facets_.emplace(face, *facet);
            }
        }
    }

    static void TearDownTestSuite()
    {
        facets_.clear();
        context_.reset();
        converter_.reset();
    }

    static std::unique_ptr<Readers::TopoDS_ShapeConverter> converter_;
    static std::unique_ptr<MeshingContext3D> context_;
    static std::string surfaceId_;
    static std::map<FaceKey, RestrictedFacet> facets_;
};

std::unique_ptr<Readers::TopoDS_ShapeConverter> WeightedDualRestrictionTest::converter_;
std::unique_ptr<MeshingContext3D> WeightedDualRestrictionTest::context_;
std::string WeightedDualRestrictionTest::surfaceId_;
std::map<FaceKey, RestrictedFacet> WeightedDualRestrictionTest::facets_;

TEST_F(WeightedDualRestrictionTest, RestrictedFacetsFormAClosedGenusZeroSurface)
{
    ASSERT_FALSE(facets_.empty());

    std::map<std::pair<NodeId, NodeId>, int> edgeFaceCount;
    std::set<NodeId> vertices;
    for (const auto& [face, facet] : facets_)
    {
        const auto& n = face.nodeIds;
        for (const auto& [a, b] : {std::make_pair(n[0], n[1]), std::make_pair(n[0], n[2]), std::make_pair(n[1], n[2])})
            ++edgeFaceCount[{std::min(a, b), std::max(a, b)}];
        vertices.insert(n.begin(), n.end());
    }

    for (const auto& [edge, count] : edgeFaceCount)
        EXPECT_EQ(count, 2) << "edge " << edge.first.value() << "-" << edge.second.value();

    const auto eulerCharacteristic = static_cast<long>(vertices.size()) - static_cast<long>(edgeFaceCount.size()) +
                                     static_cast<long>(facets_.size());
    EXPECT_EQ(eulerCharacteristic, 2);
    EXPECT_EQ(vertices.size(), SAMPLE_COUNT);
}

TEST_F(WeightedDualRestrictionTest, SurfaceCentersLieOnTheSphere)
{
    for (const auto& [face, facet] : facets_)
    {
        EXPECT_EQ(facet.surfaceId, surfaceId_);
        EXPECT_NEAR(facet.surfaceCenter.norm(), RADIUS, 1e-6);
    }
}

// ============================================================================
// A dual segment that crosses one surface twice
// ============================================================================

namespace
{

// Two tetrahedra on either side of a shared equilateral face, whose circumcentres, and so the ends of
// the face's dual segment, lie at faceCenter - lengthBefore * direction and faceCenter + lengthAfter *
// direction.
FaceKey addTetrahedraWithDualSegment(MeshData3D& meshData,
                                     const Point3D& faceCenter,
                                     const Point3D& direction,
                                     double lengthBefore,
                                     double lengthAfter)
{
    constexpr double FACE_RADIUS = 1.0;
    MeshMutator3D mutator(meshData);
    Point3D firstAxis = direction.unitOrthogonal();
    Point3D secondAxis = direction.cross(firstAxis);

    std::array<NodeId, 3> faceNodes;
    for (int corner = 0; corner < 3; ++corner)
    {
        auto angle = 2.0 * std::numbers::pi * corner / 3.0;
        faceNodes[corner] = mutator.addNode(
            faceCenter + FACE_RADIUS * (std::cos(angle) * firstAxis + std::sin(angle) * secondAxis));
    }
    // An apex at height h over the face has the circumcentre at (h^2 - FACE_RADIUS^2) / (2 h).
    auto apexHeight = [](double circumcenterHeight)
    { return circumcenterHeight + std::hypot(circumcenterHeight, FACE_RADIUS); };
    auto apexBefore = mutator.addNode(faceCenter - apexHeight(lengthBefore) * direction);
    auto apexAfter = mutator.addNode(faceCenter + apexHeight(lengthAfter) * direction);
    mutator.addElement(std::make_unique<TetrahedronElement>(
        std::array<NodeId, 4>{faceNodes[0], faceNodes[2], faceNodes[1], apexBefore}));
    mutator.addElement(std::make_unique<TetrahedronElement>(
        std::array<NodeId, 4>{faceNodes[0], faceNodes[1], faceNodes[2], apexAfter}));
    return FaceKey(faceNodes);
}

} // namespace

// The face is 200 degrees of a cylinder. The dual segment first meets the cylinder a little before the
// face's straight side, where the tessellation still has a cell, and then well inside the face.
TEST(WeightedDualRestrictionCrossingsTest, CrossingOutsideTheTrimDoesNotHideOneInsideBehindIt)
{
    constexpr double RADIUS = 2.0;
    constexpr double MINIMUM_EDGE_LENGTH = 0.2;
    constexpr double RESTRICTION_CELL_SIZE = 2.0 * MINIMUM_EDGE_LENGTH; // as WeightedDualRestriction sizes its cells
    constexpr double DEGREE = std::numbers::pi / 180.0;
    auto face = BRepBuilderAPI_MakeFace(gp_Cylinder(gp_Ax3(), RADIUS), 0.0, 200.0 * DEGREE, 0.0, 4.0).Face();
    Readers::TopoDS_ShapeConverter converter(face);
    auto& geometry = converter.getGeometryCollection();
    auto& topology = converter.getTopology();
    auto surfaceId = topology.getAllSurfaceIds().front();

    auto pointOnCylinder = [](double degrees)
    { return Point3D(RADIUS * std::cos(degrees * DEGREE), RADIUS * std::sin(degrees * DEGREE), 1.7); };
    auto outside = pointOnCylinder(-2.0);
    auto inside = pointOnCylinder(130.0);
    Point3D direction = (inside - outside).normalized();
    constexpr double FACE_DISTANCE = 0.3; // of the mesh face before the first crossing
    Point3D faceCenter = outside - FACE_DISTANCE * direction;
    MeshData3D meshData;
    auto meshFace = addTetrahedraWithDualSegment(meshData, faceCenter, direction, FACE_DISTANCE,
                                                 (inside - faceCenter).norm() + FACE_DISTANCE);

    // The premise: both are crossed, the one outside the trim first.
    SurfaceTessellation tessellation;
    tessellation.build(*geometry.getSurface(surfaceId), RESTRICTION_CELL_SIZE);
    auto crossings = tessellation.findCrossings(faceCenter, inside + FACE_DISTANCE * direction, faceCenter);
    ASSERT_EQ(crossings.size(), 2u);
    ASSERT_LT((crossings.front().point - outside).norm(), 0.1);

    WeightedDualRestriction restriction(geometry, topology, MINIMUM_EDGE_LENGTH);
    auto facet = restriction.restrict(meshFace, meshData, MeshConnectivity(meshData));

    ASSERT_TRUE(facet.has_value());
    EXPECT_EQ(facet->surfaceId, surfaceId);
    EXPECT_NEAR((facet->surfaceCenter - inside).norm(), 0.0, 1e-6);
}
