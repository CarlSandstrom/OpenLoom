#include "Meshing/Core/3D/General/CoincidentSurfaceFinder.h"

#include "CoincidentFaceShapes.h"
#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"
#include "Topology/CompositeTopologyBuilder.h"
#include "Topology/Topology3D.h"

#include <BRepPrimAPI_MakeCylinder.hxx>
#include <TopoDS_Shape.hxx>

#include <algorithm>
#include <string>
#include <vector>

#include <gtest/gtest.h>

using namespace Meshing;

namespace
{

CoincidentSurfaces findIn(const TopoDS_Shape& shape)
{
    Readers::TopoDS_ShapeConverter converter(shape);
    return CoincidentSurfaceFinder::find(converter.getGeometryCollection(), converter.getTopology());
}

} // namespace

TEST(CoincidentSurfaceFinderTest, FindsSlitAndMatchesItsEdges)
{
    Readers::TopoDS_ShapeConverter converter(TestSupport::makeSlitBox({5.0}));
    auto& geometry = converter.getGeometryCollection();
    auto& topology = converter.getTopology();

    auto coincident = CoincidentSurfaceFinder::find(geometry, topology);

    EXPECT_TRUE(coincident.otherPairs.empty());
    ASSERT_EQ(coincident.slits.size(), 1u);
    // Three of the four sides: the fourth, at the closed end, is one shared edge.
    EXPECT_EQ(coincident.slits[0].coincidentEdges.size(), 3u);
    for (auto& [edgeIds, isReversed] : coincident.slits[0].coincidentEdges)
    {
        auto& edge0 = topology.getEdge(edgeIds[0]);
        auto& edge1 = topology.getEdge(edgeIds[1]);
        auto& cornerIdAtStart = isReversed ? edge1.getEndCornerId() : edge1.getStartCornerId();
        auto& cornerIdAtEnd = isReversed ? edge1.getStartCornerId() : edge1.getEndCornerId();
        EXPECT_EQ(geometry.getCorner(edge0.getStartCornerId())->getPoint(), geometry.getCorner(cornerIdAtStart)->getPoint());
        EXPECT_EQ(geometry.getCorner(edge0.getEndCornerId())->getPoint(), geometry.getCorner(cornerIdAtEnd)->getPoint());
    }
}

TEST(CoincidentSurfaceFinderTest, FindsEachOfTwoSlits)
{
    auto coincident = findIn(TestSupport::makeSlitBox({3.0, 7.0}));

    EXPECT_EQ(coincident.slits.size(), 2u);
    EXPECT_TRUE(coincident.otherPairs.empty());
}

// A caller who merged one side of the slit into a composite wants it kept.
TEST(CoincidentSurfaceFinderTest, SurfaceInACompositeIsNoSlit)
{
    Readers::TopoDS_ShapeConverter converter(TestSupport::makeSlitBox({5.0}));
    auto& topology = converter.getTopology();
    auto slit = CoincidentSurfaceFinder::find(converter.getGeometryCollection(), topology).slits.at(0);
    auto& neighbourIds = topology.getSurface(slit.surfaceIds[0]).getAdjacentSurfaceIds();
    auto neighbourId = std::ranges::find_if(neighbourIds, [&](const std::string& surfaceId)
                                            { return surfaceId != slit.surfaceIds[1]; });
    ASSERT_NE(neighbourId, neighbourIds.end());
    auto withComposite =
        Topology3D::CompositeTopologyBuilder::build(topology, {{"side", {slit.surfaceIds[0], *neighbourId}}});

    auto coincident = CoincidentSurfaceFinder::find(converter.getGeometryCollection(), withComposite);

    EXPECT_TRUE(coincident.slits.empty());
    ASSERT_EQ(coincident.otherPairs.size(), 1u);
    EXPECT_EQ(coincident.otherPairs[0], slit.surfaceIds);
}

TEST(CoincidentSurfaceFinderTest, SmallBoxStandingOnALargerOneIsNoSlit)
{
    auto coincident = findIn(TestSupport::makeBoxStandingOnLargerBox());

    EXPECT_TRUE(coincident.slits.empty());
    EXPECT_EQ(coincident.otherPairs.size(), 1u);
}

TEST(CoincidentSurfaceFinderTest, EqualStackedBoxesAreNoSlit)
{
    auto coincident = findIn(TestSupport::makeStackedEqualBoxes());

    EXPECT_TRUE(coincident.slits.empty());
    EXPECT_EQ(coincident.otherPairs.size(), 1u);
}

TEST(CoincidentSurfaceFinderTest, FindsNothingOnACylinder)
{
    auto coincident = findIn(BRepPrimAPI_MakeCylinder(5.0, 10.0).Shape());

    EXPECT_TRUE(coincident.slits.empty());
    EXPECT_TRUE(coincident.otherPairs.empty());
}

// Next to the edge they share, the gap between them is within the tolerance.
TEST(CoincidentSurfaceFinderTest, FindsNothingWhereNeighboursTouchTangentially)
{
    auto coincident = findIn(TestSupport::makeTangentWedge());

    EXPECT_TRUE(coincident.slits.empty());
    EXPECT_TRUE(coincident.otherPairs.empty());
}
