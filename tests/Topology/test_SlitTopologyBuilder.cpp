#include "Topology/SlitTopologyBuilder.h"

#include "../Meshing/Core/CoincidentFaceShapes.h"
#include "Common/BoundingBox2D.h"
#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Meshing/Core/3D/General/CoincidentSurfaceFinder.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"
#include "Topology/CompositeTopologyBuilder.h"

#include <algorithm>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include <gtest/gtest.h>

using Topology3D::SlitTopologyBuilder;

namespace
{

std::set<std::string> toSet(const std::vector<std::string>& ids)
{
    return {ids.begin(), ids.end()};
}

void expectOnlyKnownIds(const Topology3D::Topology3D& topology)
{
    auto surfaceIds = toSet(topology.getAllSurfaceIds());
    auto edgeIds = toSet(topology.getAllEdgeIds());
    auto cornerIds = toSet(topology.getAllCornerIds());
    auto expectKnown = [](const auto& ids, const std::set<std::string>& knownIds)
    {
        for (auto& id : ids)
            EXPECT_TRUE(knownIds.contains(id)) << id;
    };

    for (auto& surfaceId : surfaceIds)
    {
        auto& surface = topology.getSurface(surfaceId);
        expectKnown(surface.getBoundaryEdgeIds(), edgeIds);
        expectKnown(surface.getCornerIds(), cornerIds);
        expectKnown(surface.getAdjacentSurfaceIds(), surfaceIds);
    }
    for (auto& edgeId : edgeIds)
    {
        auto& edge = topology.getEdge(edgeId);
        EXPECT_TRUE(cornerIds.contains(edge.getStartCornerId())) << edge.getStartCornerId();
        EXPECT_TRUE(cornerIds.contains(edge.getEndCornerId())) << edge.getEndCornerId();
        expectKnown(edge.getAdjacentSurfaceIds(), surfaceIds);
    }
    for (auto& cornerId : cornerIds)
    {
        auto& corner = topology.getCorner(cornerId);
        expectKnown(corner.getConnectedEdgeIds(), edgeIds);
        expectKnown(corner.getConnectedSurfaceIds(), surfaceIds);
    }
}

} // namespace

TEST(SlitTopologyBuilderTest, ClosesTheSlitOfABox)
{
    Readers::TopoDS_ShapeConverter converter(TestSupport::makeSlitBox({5.0}));
    auto& original = converter.getTopology();
    auto slits = Meshing::CoincidentSurfaceFinder::find(converter.getGeometryCollection(), original).slits;
    ASSERT_EQ(slits.size(), 1u);

    auto topology = SlitTopologyBuilder::build(original, slits);

    // A box of 12 edges and 8 corners, whose top is split in two: two corners
    // at the split, one edge across the top, two more edges around it, and on
    // the front and the back an edge down to a corner at the slit's end.
    EXPECT_EQ(original.getAllSurfaceIds().size(), 9u);
    EXPECT_EQ(topology.getAllSurfaceIds().size(), 7u);
    EXPECT_EQ(topology.getAllEdgeIds().size(), 17u);
    EXPECT_EQ(topology.getAllCornerIds().size(), 12u);
    for (auto& surfaceId : slits[0].surfaceIds)
        EXPECT_FALSE(toSet(topology.getAllSurfaceIds()).contains(surfaceId)) << surfaceId;
    for (auto& edgeId : topology.getAllEdgeIds())
        EXPECT_EQ(topology.getEdge(edgeId).getAdjacentSurfaceIds().size(), 2u) << edgeId;
    expectOnlyKnownIds(topology);
}

// S and T are the two sides of a slit that is closed at "end" and open at
// "a"/"b", which run opposite ways. The edge "b" is also the seam of a
// cylinder C, with a twin whose corners are not in the topology.
TEST(SlitTopologyBuilderTest, KeepsTheSeamAndCompositesOfRemainingSurfaces)
{
    using Topology3D::Corner3D;
    using Topology3D::Edge3D;
    using Topology3D::Surface3D;

    std::unordered_map<std::string, Edge3D> edges{
        {"end", Edge3D("end", "p0", "p1", {"S", "T"})},
        {"b", Edge3D("b", "p0", "p1", {"S", "C", "C"})},
        {"b_seam", Edge3D("b_seam", "b_seam_start", "b_seam_end", {"C", "C"})},
        {"a", Edge3D("a", "q1", "q0", {"T", "D"})},
    };
    std::unordered_map<std::string, Corner3D> corners{
        {"p0", Corner3D("p0", {"end", "b"}, {"S", "T", "C"})},
        {"p1", Corner3D("p1", {"end", "b"}, {"S", "T", "C"})},
        {"q0", Corner3D("q0", {"a"}, {"T", "D"})},
        {"q1", Corner3D("q1", {"a"}, {"T", "D"})},
    };
    std::unordered_map<std::string, Surface3D> surfaces{
        {"S", Surface3D("S", {"end", "b"}, {"p0", "p1"}, {"T", "C"})},
        {"T", Surface3D("T", {"end", "a"}, {"p0", "p1", "q0", "q1"}, {"S", "D"})},
        {"C", Surface3D("C", {"b", "b_seam"}, {"p0", "p1"}, {"S"}, {{"b", "b_seam"}})},
        {"D", Surface3D("D", {"a"}, {"q0", "q1"}, {"T"})},
        {"E", Surface3D("E", {}, {})},
    };
    Topology3D::SeamCollection seams;
    seams.addPair("b", "b_seam");
    Topology3D::CompositeSurfaceCollection composites;
    composites.add("outside", {"D", "E"});

    auto topology = SlitTopologyBuilder::build(Topology3D::Topology3D(surfaces, edges, corners, seams, composites),
                                               {{{"S", "T"}, {{{"b", "a"}, true}}}});

    EXPECT_EQ(toSet(topology.getAllEdgeIds()), (std::set<std::string>{"a", "b_seam"}));
    EXPECT_EQ(topology.getSeamCollection().getOriginalEdgeId("b_seam"), "a");
    EXPECT_EQ(topology.getEdge("b_seam").getStartCornerId(), "b_seam_start");
    EXPECT_EQ(topology.getCompositeSurfaceCollection().getCompositeId("D"), "outside");

    EXPECT_EQ(topology.getEdge("a").getStartCornerId(), "p1");
    EXPECT_EQ(topology.getEdge("a").getEndCornerId(), "p0");
    EXPECT_EQ(topology.getEdge("a").getAdjacentSurfaceIds(), (std::vector<std::string>{"D", "C", "C"}));
    EXPECT_EQ(toSet(topology.getAllCornerIds()), (std::set<std::string>{"p0", "p1"}));
    EXPECT_EQ(topology.getSurface("C").getEdgeLoops(), (std::vector<std::vector<std::string>>{{"a", "b_seam"}}));
    EXPECT_EQ(topology.getSurface("C").getAdjacentSurfaceIds(), (std::vector<std::string>{"D"}));
}

// The two tops meet at the slit's mouth. With both in one composite, the edge
// that joins them must go, as if the composite had been built without the slit.
TEST(SlitTopologyBuilderTest, DropsTheMouthInsideAComposite)
{
    Readers::TopoDS_ShapeConverter converter(TestSupport::makeSlitBox({5.0}));
    auto& geometry = converter.getGeometryCollection();
    std::vector<std::string> topAndFrontIds;
    for (auto& surfaceId : converter.getTopology().getAllSurfaceIds())
    {
        auto bounds = geometry.getSurface(surfaceId)->getParameterBounds();
        auto corner0 = geometry.getSurface(surfaceId)->getPoint(bounds.getUMin(), bounds.getVMin());
        auto corner1 = geometry.getSurface(surfaceId)->getPoint(bounds.getUMax(), bounds.getVMax());
        bool isTop = corner0.z() > 9.0 && corner1.z() > 9.0;
        bool isFront = corner0.y() < 1.0 && corner1.y() < 1.0;
        if (isTop || isFront) topAndFrontIds.push_back(surfaceId);
    }
    ASSERT_EQ(topAndFrontIds.size(), 3u);
    auto original =
        Topology3D::CompositeTopologyBuilder::build(converter.getTopology(), {{"topAndFront", topAndFrontIds}});
    auto slits = Meshing::CoincidentSurfaceFinder::find(geometry, original).slits;
    ASSERT_EQ(slits.size(), 1u);

    auto topology = SlitTopologyBuilder::build(original, slits);

    auto& composites = topology.getCompositeSurfaceCollection();
    for (auto& edgeId : topology.getAllEdgeIds())
    {
        auto& sides = topology.getEdge(edgeId).getAdjacentSurfaceIds();
        EXPECT_FALSE(std::ranges::all_of(sides, [&](const std::string& surfaceId)
                                         { return composites.getCompositeId(surfaceId) == "topAndFront"; }))
            << edgeId;
    }
    expectOnlyKnownIds(topology);
}
