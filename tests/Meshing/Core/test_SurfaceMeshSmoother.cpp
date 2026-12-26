#include "Meshing/Core/3D/General/SurfaceMeshSmoother.h"

#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Geometry/3D/Base/ISurface3D.h"
#include "Meshing/Core/3D/General/ElementGeometry3D.h"
#include "Meshing/Data/3D/SurfaceMesh3D.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"
#include "Topology/CompositeSurfaceCollection.h"

#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <gp_Pnt.hxx>

#include <cmath>
#include <string>
#include <vector>

#include <gtest/gtest.h>

using namespace Meshing;

// ============================================================================
// SurfaceMeshSmootherTest
//
// The fused box pair [0,1]^3 + [1,2]x[0,1]^2 has a top made of two coplanar
// faces split at x = 1. A small patch of the top straddles the split: four
// pinned corner nodes and one free node at (1, 0.5, 1), on triangles of both
// halves. Its neighbours' centroid is (0.85, 0.5, 1), so the free node moves
// whenever it is smoothed.
// ============================================================================

namespace
{

constexpr NodeId SHARED_NODE{2};

class SurfaceMeshSmootherTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        auto left = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(1.0, 1.0, 1.0)).Shape();
        auto right = BRepPrimAPI_MakeBox(gp_Pnt(1.0, 0.0, 0.0), gp_Pnt(2.0, 1.0, 1.0)).Shape();
        converter_ = std::make_unique<Readers::TopoDS_ShapeConverter>(BRepAlgoAPI_Fuse(left, right).Shape());

        findTopHalves();
        mesh_.nodes = {Point3D(0.2, 0.0, 1.0), Point3D(0.2, 1.0, 1.0), Point3D(1.0, 0.5, 1.0), Point3D(1.5, 0.0, 1.0),
                       Point3D(1.5, 1.0, 1.0)};
        mesh_.triangles = {{NodeId{0}, SHARED_NODE, NodeId{1}},
                           {NodeId{0}, NodeId{3}, SHARED_NODE},
                           {NodeId{3}, NodeId{4}, SHARED_NODE},
                           {NodeId{1}, SHARED_NODE, NodeId{4}}};
        mesh_.faceTriangleIds = {{leftHalf_, {0, 1}}, {rightHalf_, {2, 3}}};
        mesh_.edgeNodeIds = {{"rim", {NodeId{0}, NodeId{1}, NodeId{3}, NodeId{4}}}};
    }

    void findTopHalves()
    {
        for (auto& surfaceId : converter_->getTopology().getAllSurfaceIds())
        {
            auto surface = converter_->getGeometryCollection().getSurface(surfaceId);
            auto bounds = surface->getParameterBounds();
            auto centre = surface->getPoint(0.5 * (bounds.getUMin() + bounds.getUMax()),
                                            0.5 * (bounds.getVMin() + bounds.getVMax()));
            if (std::abs(centre.z() - 1.0) > 1e-9) continue;
            (centre.x() < 1.0 ? leftHalf_ : rightHalf_) = surfaceId;
        }
        ASSERT_FALSE(leftHalf_.empty());
        ASSERT_FALSE(rightHalf_.empty());
    }

    std::unique_ptr<Readers::TopoDS_ShapeConverter> converter_;
    std::string leftHalf_;
    std::string rightHalf_;
    SurfaceMesh3D mesh_;
};

} // namespace

TEST_F(SurfaceMeshSmootherTest, NodeOnTwoFacesMovesWithoutComposite)
{
    SurfaceMeshSmoother::smooth(converter_->getGeometryCollection(), {}, mesh_, 1, {}, 0.0);

    EXPECT_GT((mesh_.nodes[SHARED_NODE.value()] - Point3D(1.0, 0.5, 1.0)).norm(), 0.1);
}

// The node lies on the edge the composite dropped between its two faces, so
// projecting it onto either would pull it off the other (OPE-259).
TEST_F(SurfaceMeshSmootherTest, NodeOnTwoFacesOfOneCompositeIsPinned)
{
    Topology3D::CompositeSurfaceCollection composites;
    composites.add("top", {leftHalf_, rightHalf_});

    SurfaceMeshSmoother::smooth(converter_->getGeometryCollection(), composites, mesh_, 1, {}, 0.0);

    EXPECT_EQ(mesh_.nodes[SHARED_NODE.value()], Point3D(1.0, 0.5, 1.0));
}

// A free node at the centre of the left half's top, fanned to six pinned
// nodes on a square with one extra node on two of its sides. Its worst
// triangle angle is 45 degrees; at its neighbours' centroid (0.57, 0.43) it
// would be 35.5, so smoothing must leave it where it is (OPE-222).
TEST_F(SurfaceMeshSmootherTest, MoveThatLowersTheWorstTriangleAngleIsUndone)
{
    constexpr NodeId CENTRE{6};
    mesh_.nodes = {Point3D(0.1, 0.1, 1.0), Point3D(0.5, 0.1, 1.0), Point3D(0.9, 0.1, 1.0), Point3D(0.9, 0.5, 1.0),
                   Point3D(0.9, 0.9, 1.0), Point3D(0.1, 0.9, 1.0), Point3D(0.5, 0.5, 1.0)};
    mesh_.triangles.clear();
    for (std::size_t corner = 0; corner < 6; ++corner)
        mesh_.triangles.push_back({CENTRE, NodeId{corner}, NodeId{(corner + 1) % 6}});
    mesh_.faceTriangleIds = {{leftHalf_, {0, 1, 2, 3, 4, 5}}};
    mesh_.edgeNodeIds = {{"rim", {NodeId{0}, NodeId{1}, NodeId{2}, NodeId{3}, NodeId{4}, NodeId{5}}}};

    SurfaceMeshSmoother::smooth(converter_->getGeometryCollection(), {}, mesh_, 1, {}, 0.0);

    for (const auto& triangle : mesh_.triangles)
    {
        auto angle = ElementGeometry3D::computeMinimumTriangleAngle(
            {mesh_.nodes[triangle[0].value()], mesh_.nodes[triangle[1].value()], mesh_.nodes[triangle[2].value()]});
        EXPECT_GE(angle, 45.0 - 1e-9);
    }
}
