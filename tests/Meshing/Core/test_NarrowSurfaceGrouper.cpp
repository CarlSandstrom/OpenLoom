#include "Meshing/Core/3D/General/NarrowSurfaceGrouper.h"

#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Geometry/3D/Base/ISurface3D.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"
#include "Topology/CompositeTopologyBuilder.h"
#include "Topology/Topology3D.h"

#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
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

std::vector<std::string> sorted(std::vector<std::string> ids)
{
    std::ranges::sort(ids);
    return ids;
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

    auto grouping =
        NarrowSurfaceGrouper::group(converter.getGeometryCollection(), converter.getTopology(), {strip(stripTop)});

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
                                                {{stripTop, 0.0, {}}});

    EXPECT_TRUE(grouping.composites.empty());
    ASSERT_EQ(grouping.unmergedNarrowSurfaces.size(), 1u);
    EXPECT_EQ(grouping.unmergedNarrowSurfaces[0].surfaceId, stripTop);
}

// A box 10.01 high beside one 10 high: the step face meets both tops at 90°.
TEST(NarrowSurfaceGrouperTest, LeavesStripAtRightAngleStepUnmerged)
{
    Readers::TopoDS_ShapeConverter converter(fusedBoxes({{10.0, HEIGHT}, {10.0, HEIGHT + STRIP_WIDTH}}));
    auto step = surfaceAt(converter, {10.0, 5.0, HEIGHT + 0.5 * STRIP_WIDTH});

    auto grouping =
        NarrowSurfaceGrouper::group(converter.getGeometryCollection(), converter.getTopology(), {strip(step)});

    EXPECT_TRUE(grouping.composites.empty());
    EXPECT_TRUE(grouping.automaticCompositeIds.empty());
    ASSERT_EQ(grouping.unmergedNarrowSurfaces.size(), 1u);
    EXPECT_EQ(grouping.unmergedNarrowSurfaces[0].surfaceId, step);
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

    auto grouping = NarrowSurfaceGrouper::group(converter.getGeometryCollection(), topology, {strip(stripTop)});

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
                                                {strip(tops[1]), strip(tops[3])});

    ASSERT_EQ(grouping.composites.size(), 1u);
    EXPECT_EQ(grouping.composites[0].id, "auto_" + std::min(tops[1], tops[3]));
    EXPECT_EQ(grouping.composites[0].surfaceIds, sorted(tops));
    EXPECT_TRUE(grouping.unmergedNarrowSurfaces.empty());
}
