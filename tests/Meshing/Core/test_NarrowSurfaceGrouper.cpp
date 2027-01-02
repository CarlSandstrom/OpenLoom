#include "Meshing/Core/3D/General/NarrowSurfaceGrouper.h"

#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Geometry/3D/Base/ISurface3D.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"
#include "Topology/CompositeTopologyBuilder.h"
#include "Topology/Topology3D.h"

#include <BOPAlgo_Builder.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

using namespace Meshing;

namespace
{

constexpr double STRIP_WIDTH = 0.01;
constexpr double DEPTH = 10.0;
constexpr double HEIGHT = 10.0;

/// The boxes' strips are half as wide: too wide to join a neighbour that is
/// not flat.
constexpr double BOXES_MINIMUM_FEATURE_WIDTH = 2.0 * STRIP_WIDTH;

constexpr double PRISM_WIDTH = 10.0;
constexpr double WALL_HEIGHT = 5.0;
constexpr double PRISM_MINIMUM_FEATURE_WIDTH = 0.02;

/// The thin slots are cut into the top of a box of 10. Their width is
/// negligible at this minimum feature width.
constexpr double SLOT_WIDTH = 0.0005;
constexpr double SLOT_BOTTOM = 5.0;
constexpr double SLOTTED_BOX_MINIMUM_FEATURE_WIDTH = 0.036;

struct Box
{
    double width;
    double height;
};

/// Boxes DEPTH deep, side by side along x from x = 0, fused into one solid.
/// The fuse keeps coplanar faces of neighbouring boxes as separate faces.
TopoDS_Shape fusedBoxes(const std::vector<Box>& boxes)
{
    TopoDS_Shape fused;
    double x = 0.0;
    for (auto& box : boxes)
    {
        auto shape = BRepPrimAPI_MakeBox(gp_Pnt(x, 0.0, 0.0), gp_Pnt(x + box.width, DEPTH, box.height)).Shape();
        fused = fused.IsNull() ? shape : BRepAlgoAPI_Fuse(fused, shape).Shape();
        x += box.width;
    }
    return fused;
}

/// The outline, corners given by x and y, extruded by DEPTH along z.
TopoDS_Shape extrude(const std::vector<Point2D>& outline)
{
    BRepBuilderAPI_MakePolygon polygon;
    for (auto& corner : outline)
    {
        polygon.Add(gp_Pnt(corner.x(), corner.y(), 0.0));
    }
    polygon.Close();
    return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(polygon.Wire()).Face(), gp_Vec(0.0, 0.0, DEPTH)).Shape();
}

Point2D slopeTop(double ledgeWidth)
{
    return {0.0, WALL_HEIGHT + (PRISM_WIDTH - ledgeWidth) * std::tan(std::numbers::pi / 6.0)};
}

/// A prism whose top is a level ledge, ledgeWidth wide. It meets the slope
/// beside it at 150° and the wall at x = PRISM_WIDTH at 90°.
TopoDS_Shape prismWithLedge(double ledgeWidth)
{
    return extrude({{0.0, 0.0},
                    {PRISM_WIDTH, 0.0},
                    {PRISM_WIDTH, WALL_HEIGHT},
                    {PRISM_WIDTH - ledgeWidth, WALL_HEIGHT},
                    slopeTop(ledgeWidth)});
}

/// A box of 10 whose edge at x = 10, y = 10 is replaced by a staircase, each
/// tread and riser stepWidth wide.
TopoDS_Shape boxWithStaircase(std::size_t stepCount, double stepWidth)
{
    auto stairsWidth = static_cast<double>(stepCount) * stepWidth;
    std::vector<Point2D> outline{{0.0, 10.0}, {0.0, 0.0}, {10.0, 0.0}, {10.0, 10.0 - stairsWidth}};
    for (std::size_t step = 1; step <= stepCount; ++step)
    {
        auto climbed = static_cast<double>(step) * stepWidth;
        outline.emplace_back(10.0 - climbed, 10.0 - stairsWidth + climbed - stepWidth);
        outline.emplace_back(10.0 - climbed, 10.0 - stairsWidth + climbed);
    }
    return extrude(outline);
}

/// The face whose parameter-domain midpoint lies at center.
std::string surfaceAt(const Readers::TopoDS_ShapeConverter& converter, const Point3D& center)
{
    for (auto& surfaceId : converter.getTopology().getAllSurfaceIds())
    {
        auto surface = converter.getGeometryCollection().getSurface(surfaceId);
        auto bounds = surface->getParameterBounds();
        auto midpoint = surface->getPoint(0.5 * (bounds.getUMin() + bounds.getUMax()),
                                          0.5 * (bounds.getVMin() + bounds.getVMax()));
        if ((midpoint - center).norm() < 1e-9)
            return surfaceId;
    }
    ADD_FAILURE() << "no face centred at " << center.transpose();
    return {};
}

Point3D ledgeCenter(double ledgeWidth)
{
    return {PRISM_WIDTH - 0.5 * ledgeWidth, WALL_HEIGHT, 0.5 * DEPTH};
}

Point3D slopeCenter(double ledgeWidth)
{
    return {0.5 * (PRISM_WIDTH - ledgeWidth), 0.5 * (WALL_HEIGHT + slopeTop(ledgeWidth).y()), 0.5 * DEPTH};
}

std::vector<std::string> sorted(std::vector<std::string> ids)
{
    std::ranges::sort(ids);
    return ids;
}

/// A box of 10 with a slot in the plane x = 5, from y = slotFront to slotBack.
/// A slot that starts before y = 0 is open at the front.
TopoDS_Shape boxWithThinSlot(double slotFront, double slotBack)
{
    auto slot = BRepPrimAPI_MakeBox(gp_Pnt(5.0, slotFront, SLOT_BOTTOM),
                                    gp_Pnt(5.0 + SLOT_WIDTH, slotBack, HEIGHT + 1.0));
    return BRepAlgoAPI_Cut(fusedBoxes({{10.0, HEIGHT}}), slot.Shape()).Shape();
}

std::vector<NarrowSurface3D> narrowAlongSlot(const std::vector<std::string>& surfaceIds)
{
    std::vector<NarrowSurface3D> narrowSurfaces;
    for (auto& surfaceId : surfaceIds)
    {
        narrowSurfaces.push_back({surfaceId, SLOT_WIDTH, {}});
    }
    return narrowSurfaces;
}

NarrowSurface3D strip(const std::string& surfaceId)
{
    return {surfaceId, STRIP_WIDTH, {}};
}

} // namespace

// Boxes 10, 0.01 and 10 wide: the strip's top lies flat between the two tops.
TEST(NarrowSurfaceGrouperTest, MergesStripWithBothCoplanarNeighbours)
{
    Readers::TopoDS_ShapeConverter converter(fusedBoxes({{10.0, HEIGHT}, {STRIP_WIDTH, HEIGHT}, {10.0, HEIGHT}}));
    auto leftTop = surfaceAt(converter, {5.0, 5.0, HEIGHT});
    auto stripTop = surfaceAt(converter, {10.0 + 0.5 * STRIP_WIDTH, 5.0, HEIGHT});
    auto rightTop = surfaceAt(converter, {15.0 + STRIP_WIDTH, 5.0, HEIGHT});

    auto grouping = NarrowSurfaceGrouper::group(converter.getGeometryCollection(), converter.getTopology(),
                                                {strip(stripTop)}, BOXES_MINIMUM_FEATURE_WIDTH);

    ASSERT_EQ(grouping.composites.size(), 1u);
    EXPECT_EQ(grouping.composites[0].id, "auto_" + stripTop);
    EXPECT_EQ(grouping.composites[0].surfaceIds, sorted({leftTop, stripTop, rightTop}));
    EXPECT_EQ(grouping.automaticCompositeIds, std::vector<std::string>{"auto_" + stripTop});
    EXPECT_TRUE(grouping.unmergedNarrowSurfaces.empty());
}

// Where two curves of a surface touch, the finder reports width 0. There is
// no room to probe into such a strip, so it stays unmerged instead of failing.
TEST(NarrowSurfaceGrouperTest, LeavesStripOfNoWidthUnmerged)
{
    Readers::TopoDS_ShapeConverter converter(fusedBoxes({{10.0, HEIGHT}, {STRIP_WIDTH, HEIGHT}, {10.0, HEIGHT}}));
    auto stripTop = surfaceAt(converter, {10.0 + 0.5 * STRIP_WIDTH, 5.0, HEIGHT});

    auto grouping = NarrowSurfaceGrouper::group(converter.getGeometryCollection(), converter.getTopology(),
                                                {{stripTop, 0.0, {}}}, BOXES_MINIMUM_FEATURE_WIDTH);

    EXPECT_TRUE(grouping.composites.empty());
    ASSERT_EQ(grouping.unmergedNarrowSurfaces.size(), 1u);
    EXPECT_EQ(grouping.unmergedNarrowSurfaces[0].surfaceId, stripTop);
}

// A box 10.01 high beside one 10 high: the step face meets both tops at 90°.
TEST(NarrowSurfaceGrouperTest, LeavesStripAtRightAngleStepUnmerged)
{
    Readers::TopoDS_ShapeConverter converter(fusedBoxes({{10.0, HEIGHT}, {10.0, HEIGHT + STRIP_WIDTH}}));
    auto step = surfaceAt(converter, {10.0, 5.0, HEIGHT + 0.5 * STRIP_WIDTH});

    auto grouping = NarrowSurfaceGrouper::group(converter.getGeometryCollection(), converter.getTopology(),
                                                {strip(step)}, BOXES_MINIMUM_FEATURE_WIDTH);

    EXPECT_TRUE(grouping.composites.empty());
    EXPECT_TRUE(grouping.automaticCompositeIds.empty());
    ASSERT_EQ(grouping.unmergedNarrowSurfaces.size(), 1u);
    EXPECT_EQ(grouping.unmergedNarrowSurfaces[0].surfaceId, step);
}

// A ledge 1/200 of the minimum feature width joins the slope, the flatter of
// the two faces along it, and neither the wall nor the prism's ends.
TEST(NarrowSurfaceGrouperTest, MergesNegligibleLedgeWithFlattestNeighbour)
{
    constexpr double LEDGE_WIDTH = 1e-4;
    Readers::TopoDS_ShapeConverter converter(prismWithLedge(LEDGE_WIDTH));
    auto ledge = surfaceAt(converter, ledgeCenter(LEDGE_WIDTH));
    auto slope = surfaceAt(converter, slopeCenter(LEDGE_WIDTH));

    auto grouping = NarrowSurfaceGrouper::group(converter.getGeometryCollection(), converter.getTopology(),
                                                {{ledge, LEDGE_WIDTH, {}}}, PRISM_MINIMUM_FEATURE_WIDTH);

    ASSERT_EQ(grouping.composites.size(), 1u);
    EXPECT_EQ(grouping.composites[0].id, "auto_" + ledge);
    EXPECT_EQ(grouping.composites[0].surfaceIds, sorted({ledge, slope}));
    EXPECT_TRUE(grouping.unmergedNarrowSurfaces.empty());
}

// The same ledge at half the minimum feature width is too wide to ignore.
TEST(NarrowSurfaceGrouperTest, LeavesWiderLedgeUnmerged)
{
    constexpr double LEDGE_WIDTH = 0.01;
    Readers::TopoDS_ShapeConverter converter(prismWithLedge(LEDGE_WIDTH));
    auto ledge = surfaceAt(converter, ledgeCenter(LEDGE_WIDTH));

    auto grouping = NarrowSurfaceGrouper::group(converter.getGeometryCollection(), converter.getTopology(),
                                                {{ledge, LEDGE_WIDTH, {}}}, PRISM_MINIMUM_FEATURE_WIDTH);

    EXPECT_TRUE(grouping.composites.empty());
    ASSERT_EQ(grouping.unmergedNarrowSurfaces.size(), 1u);
    EXPECT_EQ(grouping.unmergedNarrowSurfaces[0].surfaceId, ledge);
}

// A blind hole 0.0005 from a top edge makes the 10 wide top face negligibly
// narrow at one spot. Merging it would drop a full-length right-angle edge.
TEST(NarrowSurfaceGrouperTest, LeavesWideFacePinchedAtOneSpotUnmerged)
{
    constexpr double GAP = 0.0005;
    constexpr double RADIUS = 1.0;
    constexpr double MINIMUM_FEATURE_WIDTH = 0.036;
    static_assert(GAP < NarrowSurfaceGrouper::NEGLIGIBLE_WIDTH_FRACTION * MINIMUM_FEATURE_WIDTH);
    gp_Ax2 holeAxis(gp_Pnt(10.0 - RADIUS - GAP, 5.0, 5.0), gp_Dir(0.0, 0.0, 1.0));
    BRepAlgoAPI_Cut box(fusedBoxes({{10.0, HEIGHT}}), BRepPrimAPI_MakeCylinder(holeAxis, RADIUS, HEIGHT).Shape());
    Readers::TopoDS_ShapeConverter converter(box.Shape());
    auto top = surfaceAt(converter, {5.0, 5.0, HEIGHT});

    auto grouping = NarrowSurfaceGrouper::group(converter.getGeometryCollection(), converter.getTopology(),
                                                {{top, GAP, {}}}, MINIMUM_FEATURE_WIDTH);

    EXPECT_TRUE(grouping.composites.empty());
    ASSERT_EQ(grouping.unmergedNarrowSurfaces.size(), 1u);
    EXPECT_EQ(grouping.unmergedNarrowSurfaces[0].surfaceId, top);
}

// The slot, open at the front, cuts the top and the front into faces that are
// negligibly narrow along it. Both could join the same wall of the slot, and
// the box's own edge between them would then be dropped.
TEST(NarrowSurfaceGrouperTest, KeepsEdgeBetweenFacesCutByTheSameSlot)
{
    constexpr double SLOT_BACK = 5.0;
    Readers::TopoDS_ShapeConverter converter(boxWithThinSlot(-1.0, SLOT_BACK));
    auto slotCenterX = 5.0 + 0.5 * SLOT_WIDTH;
    auto top = surfaceAt(converter, {5.0, 5.0, HEIGHT});
    auto front = surfaceAt(converter, {5.0, 0.0, 0.5 * HEIGHT});
    auto slotBottom = surfaceAt(converter, {slotCenterX, 0.5 * SLOT_BACK, SLOT_BOTTOM});
    auto slotEnd = surfaceAt(converter, {slotCenterX, SLOT_BACK, 0.5 * (SLOT_BOTTOM + HEIGHT)});

    auto grouping = NarrowSurfaceGrouper::group(converter.getGeometryCollection(), converter.getTopology(),
                                                narrowAlongSlot({top, front, slotBottom, slotEnd}),
                                                SLOTTED_BOX_MINIMUM_FEATURE_WIDTH);

    EXPECT_FALSE(grouping.composites.empty());
    for (auto& composite : grouping.composites)
    {
        EXPECT_FALSE(std::ranges::includes(composite.surfaceIds, sorted({top, front})));
    }
}

// The same slot closed at both ends: only edges as short as the slot is wide
// lie between the faces that join its wall, so all of them join it.
TEST(NarrowSurfaceGrouperTest, MergesFacesAroundBlindSlotWithOneWall)
{
    constexpr double SLOT_FRONT = 2.5;
    constexpr double SLOT_BACK = 7.5;
    Readers::TopoDS_ShapeConverter converter(boxWithThinSlot(SLOT_FRONT, SLOT_BACK));
    auto slotCenterX = 5.0 + 0.5 * SLOT_WIDTH;
    auto slotCenterZ = 0.5 * (SLOT_BOTTOM + HEIGHT);
    auto top = surfaceAt(converter, {5.0, 5.0, HEIGHT});
    auto slotBottom = surfaceAt(converter, {slotCenterX, 5.0, SLOT_BOTTOM});
    auto slotFront = surfaceAt(converter, {slotCenterX, SLOT_FRONT, slotCenterZ});
    auto slotEnd = surfaceAt(converter, {slotCenterX, SLOT_BACK, slotCenterZ});
    auto wall = surfaceAt(converter, {5.0 + SLOT_WIDTH, 5.0, slotCenterZ});

    auto grouping = NarrowSurfaceGrouper::group(converter.getGeometryCollection(), converter.getTopology(),
                                                narrowAlongSlot({top, slotBottom, slotFront, slotEnd}),
                                                SLOTTED_BOX_MINIMUM_FEATURE_WIDTH);

    ASSERT_EQ(grouping.composites.size(), 1u);
    EXPECT_EQ(grouping.composites[0].surfaceIds, sorted({top, slotBottom, slotFront, slotEnd, wall}));
    EXPECT_TRUE(grouping.unmergedNarrowSurfaces.empty());
}

// The treads and risers of a fine staircase meet each other at 90°. Joined,
// they would be a composite wider than any of them, and its edges would be
// smoothed away.
TEST(NarrowSurfaceGrouperTest, LeavesStepsOfFineStaircaseApart)
{
    constexpr std::size_t STEP_COUNT = 10;
    constexpr double STEP_WIDTH = 0.0015;
    constexpr double MINIMUM_FEATURE_WIDTH = 0.036;
    static_assert(STEP_WIDTH < NarrowSurfaceGrouper::NEGLIGIBLE_WIDTH_FRACTION * MINIMUM_FEATURE_WIDTH);
    Readers::TopoDS_ShapeConverter converter(boxWithStaircase(STEP_COUNT, STEP_WIDTH));
    std::vector<NarrowSurface3D> steps;
    std::set<std::string> stepIds;
    for (std::size_t index = 0; index < STEP_COUNT; ++index)
    {
        auto x = 10.0 - static_cast<double>(index) * STEP_WIDTH;
        auto y = 10.0 - static_cast<double>(STEP_COUNT - index) * STEP_WIDTH;
        auto tread = surfaceAt(converter, {x - 0.5 * STEP_WIDTH, y, 0.5 * DEPTH});
        auto riser = surfaceAt(converter, {x - STEP_WIDTH, y + 0.5 * STEP_WIDTH, 0.5 * DEPTH});
        steps.push_back({tread, STEP_WIDTH, {}});
        steps.push_back({riser, STEP_WIDTH, {}});
        stepIds.insert({tread, riser});
    }

    auto grouping = NarrowSurfaceGrouper::group(converter.getGeometryCollection(), converter.getTopology(), steps,
                                                MINIMUM_FEATURE_WIDTH);

    for (auto& composite : grouping.composites)
    {
        EXPECT_EQ(std::ranges::count_if(composite.surfaceIds, [&](const std::string& surfaceId)
                                        { return stepIds.contains(surfaceId); }),
                  1);
    }
    // Only the lowest tread and the highest riser have a wide neighbour.
    EXPECT_EQ(grouping.composites.size(), 2u);
    EXPECT_EQ(grouping.unmergedNarrowSurfaces.size(), 2 * STEP_COUNT - 2);
}

// A slot in a cylinder's side runs 0.0005 from the seam. The seam lies inside
// the side, so the side is not narrow there and keeps its edge with the slot.
TEST(NarrowSurfaceGrouperTest, LeavesCylinderWithSlotBesideItsSeamUnmerged)
{
    constexpr double GAP = 0.0005;
    constexpr double RADIUS = 10.0;
    constexpr double MINIMUM_FEATURE_WIDTH = 0.036;
    static_assert(GAP < NarrowSurfaceGrouper::NEGLIGIBLE_WIDTH_FRACTION * MINIMUM_FEATURE_WIDTH);
    auto slot = BRepPrimAPI_MakeBox(gp_Pnt(RADIUS - 1.0, GAP, 2.0), gp_Pnt(RADIUS + 1.0, 1.0, 7.0)).Shape();
    BRepAlgoAPI_Cut cylinder(BRepPrimAPI_MakeCylinder(RADIUS, HEIGHT).Shape(), slot);
    Readers::TopoDS_ShapeConverter converter(cylinder.Shape());
    auto side = surfaceAt(converter, {-RADIUS, 0.0, 0.5 * HEIGHT});

    auto grouping = NarrowSurfaceGrouper::group(converter.getGeometryCollection(), converter.getTopology(),
                                                {{side, GAP, {}}}, MINIMUM_FEATURE_WIDTH);

    EXPECT_TRUE(grouping.composites.empty());
    ASSERT_EQ(grouping.unmergedNarrowSurfaces.size(), 1u);
    EXPECT_EQ(grouping.unmergedNarrowSurfaces[0].surfaceId, side);
}

// The top edge face of a thin plate, at 90° to both sides. The flatter
// neighbour, at 120°, lies across its short end, so it is not a candidate.
TEST(NarrowSurfaceGrouperTest, IgnoresFlatterNeighbourAtShortEnd)
{
    constexpr double PLATE_THICKNESS = 1e-4;
    auto endOffset = WALL_HEIGHT * std::tan(std::numbers::pi / 6.0);
    BRepBuilderAPI_MakePolygon outline(gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(0.0, WALL_HEIGHT, endOffset),
                                       gp_Pnt(0.0, WALL_HEIGHT, DEPTH), gp_Pnt(0.0, 0.0, DEPTH), true);
    auto plate = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(outline.Wire()).Face(),
                                       gp_Vec(PLATE_THICKNESS, 0.0, 0.0));
    Readers::TopoDS_ShapeConverter converter(plate.Shape());
    auto strip = surfaceAt(converter, {0.5 * PLATE_THICKNESS, WALL_HEIGHT, 0.5 * (endOffset + DEPTH)});
    auto side0 = surfaceAt(converter, {0.0, 0.5 * WALL_HEIGHT, 0.5 * DEPTH});
    auto side1 = surfaceAt(converter, {PLATE_THICKNESS, 0.5 * WALL_HEIGHT, 0.5 * DEPTH});

    auto grouping = NarrowSurfaceGrouper::group(converter.getGeometryCollection(), converter.getTopology(),
                                                {{strip, PLATE_THICKNESS, {}}}, PRISM_MINIMUM_FEATURE_WIDTH);

    ASSERT_EQ(grouping.composites.size(), 1u);
    // Both sides meet the strip at 90°, so rounding decides which one it joins.
    auto& members = grouping.composites[0].surfaceIds;
    EXPECT_TRUE(members == sorted({strip, side0}) || members == sorted({strip, side1}));
}

// The top of a prism with a triangular outline meets both long neighbours at
// 45°.
TEST(NarrowSurfaceGrouperTest, LeavesNegligibleStripAtSharpFoldsUnmerged)
{
    constexpr double TOP_WIDTH = 1e-4;
    Readers::TopoDS_ShapeConverter converter(
        extrude({{0.0, 0.0}, {TOP_WIDTH, 0.0}, {0.5 * TOP_WIDTH, -0.5 * TOP_WIDTH}}));
    auto top = surfaceAt(converter, {0.5 * TOP_WIDTH, 0.0, 0.5 * DEPTH});

    auto grouping = NarrowSurfaceGrouper::group(converter.getGeometryCollection(), converter.getTopology(),
                                                {{top, TOP_WIDTH, {}}}, PRISM_MINIMUM_FEATURE_WIDTH);

    EXPECT_TRUE(grouping.composites.empty());
    EXPECT_EQ(grouping.unmergedNarrowSurfaces.size(), 1u);
}

// A fin stands on the curve between ledge and slope. A composite of the two
// would keep that curve and fall apart, so the ledge joins the wall instead.
TEST(NarrowSurfaceGrouperTest, SkipsNeighbourAcrossCurveOfThreeSurfaces)
{
    constexpr double LEDGE_WIDTH = 1e-4;
    gp_Pnt finBottom(PRISM_WIDTH - LEDGE_WIDTH, WALL_HEIGHT, 0.0);
    gp_Pnt finTop(PRISM_WIDTH - LEDGE_WIDTH, 3.0 * WALL_HEIGHT, 0.0);
    BOPAlgo_Builder builder;
    builder.AddArgument(prismWithLedge(LEDGE_WIDTH));
    builder.AddArgument(
        BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeEdge(finBottom, finTop).Edge(), gp_Vec(0.0, 0.0, DEPTH)).Shape());
    builder.Perform();
    Readers::TopoDS_ShapeConverter converter(builder.Shape());
    auto ledge = surfaceAt(converter, ledgeCenter(LEDGE_WIDTH));
    auto wall = surfaceAt(converter, {PRISM_WIDTH, 0.5 * WALL_HEIGHT, 0.5 * DEPTH});

    auto grouping = NarrowSurfaceGrouper::group(converter.getGeometryCollection(), converter.getTopology(),
                                                {{ledge, LEDGE_WIDTH, {}}}, PRISM_MINIMUM_FEATURE_WIDTH);

    ASSERT_EQ(grouping.composites.size(), 1u);
    EXPECT_EQ(grouping.composites[0].surfaceIds, sorted({ledge, wall}));
    EXPECT_NO_THROW(Topology3D::CompositeTopologyBuilder::build(converter.getTopology(), grouping.composites));
}

// The strip lies flat between two caller composites. It may join only one of
// them; the other stays as the caller named it.
TEST(NarrowSurfaceGrouperTest, JoinsOneOfTwoCallerComposites)
{
    Readers::TopoDS_ShapeConverter converter(fusedBoxes({{10.0, HEIGHT}, {STRIP_WIDTH, HEIGHT}, {10.0, HEIGHT}}));
    auto leftTop = surfaceAt(converter, {5.0, 5.0, HEIGHT});
    auto leftFront = surfaceAt(converter, {5.0, 0.0, 0.5 * HEIGHT});
    auto stripTop = surfaceAt(converter, {10.0 + 0.5 * STRIP_WIDTH, 5.0, HEIGHT});
    auto rightTop = surfaceAt(converter, {15.0 + STRIP_WIDTH, 5.0, HEIGHT});
    auto rightFront = surfaceAt(converter, {15.0 + STRIP_WIDTH, 0.0, 0.5 * HEIGHT});
    std::vector<Topology3D::CompositeSurface> callerComposites{{"left", sorted({leftTop, leftFront})},
                                                               {"right", sorted({rightTop, rightFront})}};
    auto topology = Topology3D::CompositeTopologyBuilder::build(converter.getTopology(), callerComposites);

    auto grouping = NarrowSurfaceGrouper::group(converter.getGeometryCollection(), topology,
                                                {strip(stripTop)}, BOXES_MINIMUM_FEATURE_WIDTH);

    ASSERT_EQ(grouping.automaticCompositeIds.size(), 1u);
    auto& extendedId = grouping.automaticCompositeIds[0];
    auto& untouched = extendedId == "left" ? callerComposites[1] : callerComposites[0];
    auto& original = extendedId == "left" ? callerComposites[0] : callerComposites[1];
    auto expectedMembers = original.surfaceIds;
    expectedMembers.push_back(stripTop);

    ASSERT_EQ(grouping.composites.size(), 2u);
    auto extended = std::ranges::find(grouping.composites, extendedId, &Topology3D::CompositeSurface::id);
    ASSERT_NE(extended, grouping.composites.end());
    EXPECT_EQ(extended->surfaceIds, sorted(expectedMembers));
    auto kept = std::ranges::find(grouping.composites, untouched.id, &Topology3D::CompositeSurface::id);
    ASSERT_NE(kept, grouping.composites.end());
    EXPECT_EQ(kept->surfaceIds, untouched.surfaceIds);
    EXPECT_TRUE(grouping.unmergedNarrowSurfaces.empty());

    EXPECT_NO_THROW(Topology3D::CompositeTopologyBuilder::build(topology, grouping.composites));
}

// Boxes 10, 0.01, 10, 0.01 and 10 wide: both strips' tops share the middle
// top, so all five tops end in one composite.
TEST(NarrowSurfaceGrouperTest, StripsSharingAFlatNeighbourEndInOneComposite)
{
    Readers::TopoDS_ShapeConverter converter(fusedBoxes(
        {{10.0, HEIGHT}, {STRIP_WIDTH, HEIGHT}, {10.0, HEIGHT}, {STRIP_WIDTH, HEIGHT}, {10.0, HEIGHT}}));
    std::vector<std::string> tops{
        surfaceAt(converter, {5.0, 5.0, HEIGHT}),
        surfaceAt(converter, {10.0 + 0.5 * STRIP_WIDTH, 5.0, HEIGHT}),
        surfaceAt(converter, {15.0 + STRIP_WIDTH, 5.0, HEIGHT}),
        surfaceAt(converter, {20.0 + 1.5 * STRIP_WIDTH, 5.0, HEIGHT}),
        surfaceAt(converter, {25.0 + 2.0 * STRIP_WIDTH, 5.0, HEIGHT}),
    };

    auto grouping = NarrowSurfaceGrouper::group(converter.getGeometryCollection(), converter.getTopology(),
                                                {strip(tops[1]), strip(tops[3])}, BOXES_MINIMUM_FEATURE_WIDTH);

    ASSERT_EQ(grouping.composites.size(), 1u);
    EXPECT_EQ(grouping.composites[0].id, "auto_" + std::min(tops[1], tops[3]));
    EXPECT_EQ(grouping.composites[0].surfaceIds, sorted(tops));
    EXPECT_TRUE(grouping.unmergedNarrowSurfaces.empty());
}
