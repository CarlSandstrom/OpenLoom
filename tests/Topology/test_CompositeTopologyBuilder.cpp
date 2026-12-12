#include "Common/Exceptions/TopologyException.h"
#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Geometry/3D/Base/ISurface3D.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"
#include "Topology/CompositeTopologyBuilder.h"

#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <string>
#include <vector>

#include <gtest/gtest.h>

using Topology3D::CompositeTopologyBuilder;

namespace
{

bool contains(const std::vector<std::string>& ids, const std::string& id)
{
    return std::ranges::find(ids, id) != ids.end();
}

// ============================================================================
// A periodic surface split into two members, as at x = -170 on
// Flanged_Housing: lateral faces A (lower) and B (upper) meet on circle "mid",
// each has its own seam and seam twin, and caps close the ends.
//
//   cap_top   --- top ---   B (seamB, seamB_seam)
//                 mid       v_mid joins seamA, seamB and mid
//   A (seamA, seamA_seam) --- bottom --- cap_bottom
// ============================================================================

Topology3D::Topology3D makeSplitCylinderTopology()
{
    using Topology3D::Corner3D;
    using Topology3D::Edge3D;
    using Topology3D::Surface3D;

    std::unordered_map<std::string, Edge3D> edges{
        {"bottom", Edge3D("bottom", "v_bottom", "v_bottom", {"cap_bottom", "A"})},
        {"mid", Edge3D("mid", "v_mid", "v_mid", {"A", "B"})},
        {"top", Edge3D("top", "v_top", "v_top", {"B", "cap_top"})},
        {"seamA", Edge3D("seamA", "v_bottom", "v_mid", {"A", "A"})},
        {"seamA_seam", Edge3D("seamA_seam", "seamA_seam_start", "seamA_seam_end", {"A", "A"})},
        {"seamB", Edge3D("seamB", "v_mid", "v_top", {"B", "B"})},
        {"seamB_seam", Edge3D("seamB_seam", "seamB_seam_start", "seamB_seam_end", {"B", "B"})},
    };

    std::unordered_map<std::string, Corner3D> corners{
        {"v_bottom", Corner3D("v_bottom", {"bottom", "seamA"}, {"cap_bottom", "A"})},
        {"v_mid", Corner3D("v_mid", {"mid", "seamA", "seamB"}, {"A", "B"})},
        {"v_top", Corner3D("v_top", {"top", "seamB"}, {"B", "cap_top"})},
    };

    std::unordered_map<std::string, Surface3D> surfaces{
        {"cap_bottom", Surface3D("cap_bottom", {"bottom"}, {"v_bottom"}, {"A"})},
        {"A", Surface3D("A", {"bottom", "seamA", "mid", "seamA_seam"}, {"v_bottom", "v_mid"}, {"cap_bottom", "B"},
                        {{"bottom"}, {"seamA", "mid", "seamA_seam"}})},
        {"B", Surface3D("B", {"mid", "seamB", "top", "seamB_seam"}, {"v_mid", "v_top"}, {"A", "cap_top"})},
        {"cap_top", Surface3D("cap_top", {"top"}, {"v_top"}, {"B"})},
    };

    Topology3D::SeamCollection seams;
    seams.addPair("seamA", "seamA_seam");
    seams.addPair("seamB", "seamB_seam");

    return Topology3D::Topology3D(surfaces, edges, corners, seams);
}

std::set<std::string> toSet(const std::vector<std::string>& ids)
{
    return {ids.begin(), ids.end()};
}

} // namespace

// ============================================================================
// Split cylinder: internal edges, seams and corners
// ============================================================================

TEST(CompositeTopologyBuilderTest, DropsInternalEdgesSeamsAndCorners)
{
    auto topology = CompositeTopologyBuilder::build(makeSplitCylinderTopology(), {{"bore", {"A", "B"}}});

    EXPECT_EQ(toSet(topology.getAllEdgeIds()), (std::set<std::string>{"bottom", "top"}));
    EXPECT_EQ(toSet(topology.getAllCornerIds()), (std::set<std::string>{"v_bottom", "v_top"}));
    EXPECT_TRUE(topology.getSeamCollection().empty());

    EXPECT_EQ(topology.getSurface("A").getBoundaryEdgeIds(), (std::vector<std::string>{"bottom"}));
    EXPECT_EQ(topology.getSurface("A").getCornerIds(), (std::vector<std::string>{"v_bottom"}));
    EXPECT_EQ(topology.getSurface("A").getEdgeLoops(), (std::vector<std::vector<std::string>>{{"bottom"}}));
    EXPECT_EQ(topology.getSurface("B").getBoundaryEdgeIds(), (std::vector<std::string>{"top"}));

    EXPECT_EQ(topology.getCorner("v_bottom").getConnectedEdgeIds(), (std::set<std::string>{"bottom"}));
}

TEST(CompositeTopologyBuilderTest, CarriesTheGroups)
{
    auto topology = CompositeTopologyBuilder::build(makeSplitCylinderTopology(), {{"bore", {"A", "B"}}});

    auto& composites = topology.getCompositeSurfaceCollection();
    EXPECT_EQ(composites.getCompositeId("A"), "bore");
    EXPECT_EQ(composites.getCompositeId("B"), "bore");
    EXPECT_EQ(composites.getCompositeId("cap_top"), "cap_top");
}

TEST(CompositeTopologyBuilderTest, KeepsSeamsOfSurfacesOutsideAnyComposite)
{
    auto topology = CompositeTopologyBuilder::build(makeSplitCylinderTopology(), {{"lower", {"cap_bottom", "A"}}});

    EXPECT_EQ(toSet(topology.getAllEdgeIds()), (std::set<std::string>{"mid", "top", "seamB", "seamB_seam"}));
    EXPECT_TRUE(topology.getSeamCollection().isSeamTwin("seamB_seam"));
    EXPECT_FALSE(topology.getSeamCollection().isSeamTwin("seamA_seam"));
    EXPECT_EQ(toSet(topology.getAllCornerIds()), (std::set<std::string>{"v_mid", "v_top"}));
}

// An open edge has one adjacent surface, as on Flanged_Housing's face_1
// (edge_4, edge_6): it borders the composite and keeps its protection.
TEST(CompositeTopologyBuilderTest, KeepsOpenEdgesOfMembers)
{
    using Topology3D::Corner3D;
    using Topology3D::Edge3D;
    using Topology3D::Surface3D;

    std::unordered_map<std::string, Edge3D> edges{
        {"shared", Edge3D("shared", "c0", "c1", {"P", "Q"})},
        {"open", Edge3D("open", "c0", "c1", {"P"})},
        {"rim", Edge3D("rim", "c0", "c1", {"Q"})},
    };
    std::unordered_map<std::string, Corner3D> corners{
        {"c0", Corner3D("c0", {"shared", "open", "rim"}, {"P", "Q"})},
        {"c1", Corner3D("c1", {"shared", "open", "rim"}, {"P", "Q"})},
    };
    std::unordered_map<std::string, Surface3D> surfaces{
        {"P", Surface3D("P", {"shared", "open"}, {"c0", "c1"}, {"Q"})},
        {"Q", Surface3D("Q", {"shared", "rim"}, {"c0", "c1"}, {"P"})},
    };
    Topology3D::Topology3D original(surfaces, edges, corners, Topology3D::SeamCollection{});

    auto topology = CompositeTopologyBuilder::build(original, {{"sheet", {"P", "Q"}}});

    EXPECT_EQ(toSet(topology.getAllEdgeIds()), (std::set<std::string>{"open", "rim"}));
    EXPECT_EQ(topology.getSurface("P").getBoundaryEdgeIds(), (std::vector<std::string>{"open"}));
}

TEST(CompositeTopologyBuilderTest, NoCompositesKeepsEverything)
{
    auto original = makeSplitCylinderTopology();
    auto topology = CompositeTopologyBuilder::build(original, {});

    EXPECT_EQ(toSet(topology.getAllEdgeIds()), toSet(original.getAllEdgeIds()));
    EXPECT_EQ(toSet(topology.getAllCornerIds()), toSet(original.getAllCornerIds()));
    EXPECT_EQ(topology.getSeamCollection().getSeamTwinEdgeIds().size(), 2u);
    EXPECT_TRUE(topology.getCompositeSurfaceCollection().empty());
}

// ============================================================================
// A topology that already has composites
// ============================================================================

// The bore's members no longer share an edge, so cap_bottom joins them only
// because the existing composite counts as connected.
TEST(CompositeTopologyBuilderTest, ExtendsAnExistingComposite)
{
    auto bore = CompositeTopologyBuilder::build(makeSplitCylinderTopology(), {{"bore", {"A", "B"}}});

    auto topology = CompositeTopologyBuilder::build(bore, {{"bore", {"cap_bottom", "A", "B"}}});

    EXPECT_EQ(toSet(topology.getAllEdgeIds()), (std::set<std::string>{"top"}));
    EXPECT_EQ(toSet(topology.getAllCornerIds()), (std::set<std::string>{"v_top"}));
    EXPECT_EQ(topology.getCompositeSurfaceCollection().getCompositeId("cap_bottom"), "bore");
}

TEST(CompositeTopologyBuilderTest, RebuildingWithTheSameCompositesChangesNothing)
{
    auto bore = CompositeTopologyBuilder::build(makeSplitCylinderTopology(), {{"bore", {"A", "B"}}});

    auto topology = CompositeTopologyBuilder::build(bore, {{"bore", {"A", "B"}}});

    EXPECT_EQ(toSet(topology.getAllEdgeIds()), toSet(bore.getAllEdgeIds()));
    EXPECT_EQ(toSet(topology.getAllCornerIds()), toSet(bore.getAllCornerIds()));
    EXPECT_EQ(topology.getCompositeSurfaceCollection().getMembersByComposite(),
              bore.getCompositeSurfaceCollection().getMembersByComposite());
}

TEST(CompositeTopologyBuilderTest, ThrowsOnSplittingAnExistingComposite)
{
    auto bore = CompositeTopologyBuilder::build(makeSplitCylinderTopology(), {{"bore", {"A", "B"}}});

    EXPECT_THROW(CompositeTopologyBuilder::build(bore, {{"lower", {"cap_bottom", "A"}}, {"upper", {"B", "cap_top"}}}),
                 OpenLoom::TopologyException);
}

TEST(CompositeTopologyBuilderTest, ThrowsOnDroppingAnExistingComposite)
{
    auto bore = CompositeTopologyBuilder::build(makeSplitCylinderTopology(), {{"bore", {"A", "B"}}});

    EXPECT_THROW(CompositeTopologyBuilder::build(bore, {}), OpenLoom::TopologyException);
}

// ============================================================================
// Invalid groups
// ============================================================================

TEST(CompositeTopologyBuilderTest, ThrowsOnUnknownSurface)
{
    EXPECT_THROW(CompositeTopologyBuilder::build(makeSplitCylinderTopology(), {{"bore", {"A", "Z"}}}),
                 OpenLoom::TopologyException);
}

TEST(CompositeTopologyBuilderTest, ThrowsOnSurfaceInTwoGroups)
{
    EXPECT_THROW(CompositeTopologyBuilder::build(makeSplitCylinderTopology(),
                                                 {{"lower", {"cap_bottom", "A"}}, {"upper", {"A", "B"}}}),
                 OpenLoom::TopologyException);
}

TEST(CompositeTopologyBuilderTest, ThrowsOnFewerThanTwoMembers)
{
    EXPECT_THROW(CompositeTopologyBuilder::build(makeSplitCylinderTopology(), {{"bore", {"A"}}}),
                 OpenLoom::TopologyException);
}

TEST(CompositeTopologyBuilderTest, ThrowsOnMembersNotConnected)
{
    EXPECT_THROW(CompositeTopologyBuilder::build(makeSplitCylinderTopology(), {{"caps", {"cap_bottom", "cap_top"}}}),
                 OpenLoom::TopologyException);
}

TEST(CompositeTopologyBuilderTest, ThrowsOnCompositeIdEqualToSurfaceId)
{
    EXPECT_THROW(CompositeTopologyBuilder::build(makeSplitCylinderTopology(), {{"A", {"A", "B"}}}),
                 OpenLoom::TopologyException);
}

TEST(CompositeTopologyBuilderTest, ThrowsOnRepeatedCompositeId)
{
    EXPECT_THROW(CompositeTopologyBuilder::build(makeSplitCylinderTopology(),
                                                 {{"pair", {"cap_bottom", "A"}}, {"pair", {"B", "cap_top"}}}),
                 OpenLoom::TopologyException);
}

// ============================================================================
// Fused box pair from OCC: [0,1]^3 and [1,2]x[0,1]^2. The fuse leaves the
// coplanar halves of the top, bottom, front and back as separate faces.
// The composite is the top and front halves together: the edges between the
// halves and along the top-front crease are internal, the corner where all four
// meet is dropped, and the composite's border edges stay.
// ============================================================================

class CompositeTopologyBuilderFusedBoxTest : public ::testing::Test
{
protected:
    static void SetUpTestSuite()
    {
        auto left = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(1.0, 1.0, 1.0)).Shape();
        auto right = BRepPrimAPI_MakeBox(gp_Pnt(1.0, 0.0, 0.0), gp_Pnt(2.0, 1.0, 1.0)).Shape();
        converter_ = std::make_unique<Readers::TopoDS_ShapeConverter>(BRepAlgoAPI_Fuse(left, right).Shape());
    }

    static void TearDownTestSuite()
    {
        converter_.reset();
    }

    // Names each face by where the middle of its parameter domain lands.
    static std::map<std::string, std::string> nameFaces()
    {
        std::map<std::string, std::string> names;
        for (auto& surfaceId : converter_->getTopology().getAllSurfaceIds())
        {
            auto surface = converter_->getGeometryCollection().getSurface(surfaceId);
            auto bounds = surface->getParameterBounds();
            auto center = surface->getPoint(0.5 * (bounds.getUMin() + bounds.getUMax()),
                                            0.5 * (bounds.getVMin() + bounds.getVMax()));
            std::string side = center.x() < 1.0 ? "_left" : "_right";
            if (std::abs(center.z() - 1.0) < 1e-9)
                names["top" + side] = surfaceId;
            else if (std::abs(center.y()) < 1e-9)
                names["front" + side] = surfaceId;
        }
        return names;
    }

    static std::unique_ptr<Readers::TopoDS_ShapeConverter> converter_;
};

std::unique_ptr<Readers::TopoDS_ShapeConverter> CompositeTopologyBuilderFusedBoxTest::converter_;

TEST_F(CompositeTopologyBuilderFusedBoxTest, DropsInternalEdgesAndCornersAndKeepsBorder)
{
    auto& original = converter_->getTopology();
    ASSERT_EQ(original.getAllSurfaceIds().size(), 10u);

    auto names = nameFaces();
    ASSERT_EQ(names.size(), 4u);
    std::vector<std::string> members{names["top_left"], names["top_right"], names["front_left"], names["front_right"]};

    auto topology = CompositeTopologyBuilder::build(original, {{"top_front", members}});

    // 20 edges in the fused box; the 4 internal ones are the two half-splits
    // and the two halves of the crease.
    EXPECT_EQ(original.getAllEdgeIds().size(), 20u);
    EXPECT_EQ(topology.getAllEdgeIds().size(), 16u);
    // 12 corners; only (1, 0, 1) has all its edges inside the composite.
    EXPECT_EQ(original.getAllCornerIds().size(), 12u);
    EXPECT_EQ(topology.getAllCornerIds().size(), 11u);

    std::set<std::string> memberSet(members.begin(), members.end());
    for (auto& edgeId : original.getAllEdgeIds())
    {
        auto& adjacentSurfaceIds = original.getEdge(edgeId).getAdjacentSurfaceIds();
        bool inside = std::ranges::all_of(adjacentSurfaceIds, [&](const std::string& id)
                                          { return memberSet.contains(id); });
        EXPECT_EQ(contains(topology.getAllEdgeIds(), edgeId), !inside) << edgeId;
    }

    for (auto& surfaceId : topology.getAllSurfaceIds())
    {
        auto& surface = topology.getSurface(surfaceId);
        for (auto& edgeId : surface.getBoundaryEdgeIds())
            EXPECT_TRUE(contains(topology.getAllEdgeIds(), edgeId)) << surfaceId << " references " << edgeId;
        for (auto& cornerId : surface.getCornerIds())
            EXPECT_TRUE(contains(topology.getAllCornerIds(), cornerId)) << surfaceId << " references " << cornerId;
    }
}

// ============================================================================
// CompositeSurfaceCollection::groupByComposite
// ============================================================================

TEST(CompositeSurfaceCollectionTest, GroupByCompositeMergesMembersAndKeepsOthers)
{
    Topology3D::CompositeSurfaceCollection collection;
    collection.add("bore", {"face_1", "face_6"});

    auto grouped = collection.groupByComposite({{"face_1", {0, 1}}, {"face_2", {2}}, {"face_6", {3}}});

    EXPECT_EQ(grouped, (std::map<std::string, std::vector<std::size_t>>{{"bore", {0, 1, 3}}, {"face_2", {2}}}));
}

TEST(CompositeSurfaceCollectionTest, GetMembersByCompositeListsSortedMembers)
{
    Topology3D::CompositeSurfaceCollection collection;
    collection.add("bore", {"face_6", "face_1"});
    collection.add("rim", {"face_9", "face_3"});

    EXPECT_EQ(collection.getMembersByComposite(),
              (std::map<std::string, std::vector<std::string>>{{"bore", {"face_1", "face_6"}},
                                                               {"rim", {"face_3", "face_9"}}}));
}
