#include "Meshing/Core/3D/RCDT/ProtectingBallPlacer.h"

#include "ExampleShapes3D.h"
#include "SaddleShape.h"

#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Meshing/Core/3D/General/BoundaryDiscretizer3D.h"
#include "Meshing/Data/3D/DiscretizationResult3D.h"
#include "Readers/OpenCascade/StepReader3D.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"
#include "Topology/SeamCollection.h"
#include "Topology/Topology3D.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

using namespace Meshing;

// ============================================================================
// ProtectingBallPlacerTest
//
// The three conditions CGAL Mesh_3's protection guarantees, and the reason
// the placer exists: our older protection broke them on every model measured
// (OPE-186), and the CGAL-style refinement path only terminates cleanly on
// protection that satisfies them.
//
//   1. No protected point is hidden by another ball: |p - q|^2 >= w_q - w_p.
//   2. Balls that are not neighbours on a curve are disjoint.
//   3. Neighbours along a curve overlap, so the whole curve is covered.
// ============================================================================

namespace
{

struct Protection
{
    DiscretizationResult3D discretization;
    std::unordered_map<size_t, double> weights;
    std::unordered_set<size_t> flooredBySurfaceCap;
};

/// A chord tolerance that flags no pair of neighbours: the approximation
/// check stays out of tests about other conditions.
constexpr double NO_CHORD_BOUND = std::numeric_limits<double>::infinity();

Protection protect(const TopoDS_Shape& shape,
                   const Geometry3D::DiscretizationSettings3D& settings,
                   double chordDeviationTolerance,
                   double maximumRadius = std::numeric_limits<double>::infinity())
{
    const Readers::TopoDS_ShapeConverter converter(shape);
    auto discretization =
        BoundaryDiscretizer3D::discretize(converter.getGeometryCollection(), converter.getTopology(), settings);
    auto balls = ProtectingBallPlacer::place(*discretization, converter.getTopology(),
                                             converter.getGeometryCollection(),
                                             {ProtectingBallPlacer::defaultMinimumSize(converter.getGeometryCollection().getBoundingBox()),
                                              chordDeviationTolerance, maximumRadius});
    return {std::move(*discretization), std::move(balls.weights), std::move(balls.flooredBySurfaceCap)};
}

std::set<std::pair<size_t, size_t>> neighbours(const DiscretizationResult3D& discretization)
{
    std::set<std::pair<size_t, size_t>> pairs;
    for (const auto& [edgeId, chain] : discretization.edgeIdToPointIndicesMap)
        for (size_t i = 0; i + 1 < chain.size(); ++i)
            pairs.insert(std::minmax(chain[i], chain[i + 1]));
    return pairs;
}

/// With minimumSize set, two non-neighbours may intersect when both radii are
/// at most minimumSize: repair stops shrinking there (CGAL's minimal_size).
void expectCgalProtectionConditions(const Protection& protection, const std::optional<double>& minimumSize = std::nullopt)
{
    const auto& points = protection.discretization.points;
    const auto adjacent = neighbours(protection.discretization);
    ASSERT_FALSE(protection.weights.empty());
    auto atMinimumSize = [&](double weight)
    { return minimumSize && std::sqrt(weight) <= *minimumSize * (1.0 + 1e-9); };

    for (const auto& [i, wi] : protection.weights)
        for (const auto& [j, wj] : protection.weights)
        {
            if (i >= j)
                continue;
            const double distance = (points[i] - points[j]).norm();
            EXPECT_GE(distance * distance, wj - wi) << "point " << i << " is hidden by the ball of " << j;
            EXPECT_GE(distance * distance, wi - wj) << "point " << j << " is hidden by the ball of " << i;
            if (!adjacent.count({i, j}) && !(atMinimumSize(wi) && atMinimumSize(wj)))
                EXPECT_GE(distance, std::sqrt(wi) + std::sqrt(wj))
                    << "balls of " << i << " and " << j << " intersect but are not neighbours";
        }

    for (const auto& [a, b] : adjacent)
    {
        if (!protection.weights.count(a) || !protection.weights.count(b))
            continue;
        EXPECT_LT((points[a] - points[b]).norm(), std::sqrt(protection.weights.at(a)) + std::sqrt(protection.weights.at(b)))
            << "neighbours " << a << " and " << b << " do not overlap: the curve between them is uncovered";
    }
}

constexpr double LARGE_ARC_RADIUS = 65.0;
// Tall enough that the cap from the opposite end face (half their distance)
// stays above the pi/8 spacing of 25.4.
constexpr double LARGE_ARC_HEIGHT = 100.0;
constexpr double CHORD_DEVIATION_TOLERANCE = 0.1;
// The sag of one pi/8 span of the discretization; segments the chord check
// leaves alone are longer still, as neighbours sit 1.8 radii apart.
const double PI_OVER_8_SAG = LARGE_ARC_RADIUS * (1.0 - std::cos(std::numbers::pi / 16.0));
// How far a point may lie off the circle, and off the circle's plane, and
// still count as on it.
constexpr double ON_CIRCLE_RADIUS_TOLERANCE = 1e-6;
constexpr double ON_CIRCLE_HEIGHT_TOLERANCE = 1e-9;

/// The sag of every chord between neighbours on the cylinder's circles: the
/// chains whose points all lie on the radius at one height.
std::vector<double> circleChordSags(const Protection& protection)
{
    auto& points = protection.discretization.points;
    std::vector<double> sags;
    for (auto& [edgeId, chain] : protection.discretization.edgeIdToPointIndicesMap)
    {
        auto onCircle = std::ranges::all_of(chain, [&](size_t index)
                                            {
                                                auto& point = points[index];
                                                return std::abs(std::hypot(point.x(), point.y()) - LARGE_ARC_RADIUS) < ON_CIRCLE_RADIUS_TOLERANCE &&
                                                       std::abs(point.z() - points[chain.front()].z()) < ON_CIRCLE_HEIGHT_TOLERANCE; });
        if (!onCircle) continue;
        for (size_t i = 0; i + 1 < chain.size(); ++i)
        {
            auto halfChord = (points[chain[i + 1]] - points[chain[i]]).norm() / 2.0;
            sags.push_back(LARGE_ARC_RADIUS - std::sqrt(LARGE_ARC_RADIUS * LARGE_ARC_RADIUS - halfChord * halfChord));
        }
    }
    return sags;
}

Protection protectLargeCylinder(double chordDeviationTolerance)
{
    return protect(BRepPrimAPI_MakeCylinder(LARGE_ARC_RADIUS, LARGE_ARC_HEIGHT).Shape(),
                   Geometry3D::DiscretizationSettings3D(std::nullopt, std::numbers::pi / 8.0), chordDeviationTolerance);
}

/// buildTangentCornerPrism()'s square side and height.
constexpr double TANGENT_PRISM_SIDE = 10.0;
constexpr double TANGENT_PRISM_HEIGHT = 5.0;

/// A 10 x 10 square less a quarter disc of radius 10, extruded: at two of its
/// corners the straight edge and the arc leave in the same direction.
TopoDS_Shape buildTangentCornerPrism()
{
    gp_Pnt cusp(0.0, 0.0, 0.0);
    gp_Pnt square(TANGENT_PRISM_SIDE, 0.0, 0.0);
    gp_Pnt arcEnd(TANGENT_PRISM_SIDE, TANGENT_PRISM_SIDE, 0.0);
    gp_Pnt arcMiddle(TANGENT_PRISM_SIDE * std::numbers::sqrt2 / 2.0, TANGENT_PRISM_SIDE * (1.0 - std::numbers::sqrt2 / 2.0), 0.0);
    auto wire = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(cusp, square), BRepBuilderAPI_MakeEdge(square, arcEnd),
                                        BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(arcEnd, arcMiddle, cusp).Value()))
                    .Wire();
    return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(wire).Face(), gp_Vec(0.0, 0.0, TANGENT_PRISM_HEIGHT)).Shape();
}

/// Whether point is one of the prism's four corners where line meets arc smoothly.
bool isTangentCorner(const Point3D& point)
{
    Point2D arcEnd(TANGENT_PRISM_SIDE, TANGENT_PRISM_SIDE);
    return point.head<2>().norm() < 1e-9 || (point.head<2>() - arcEnd).norm() < 1e-9;
}

} // namespace

TEST(ProtectingBallPlacerTest, SaddleProtectionMeetsCgalConditions)
{
    expectCgalProtectionConditions(
        protect(TestSupport::buildSaddleSolid(), Geometry3D::DiscretizationSettings3D(std::nullopt, std::numbers::pi / 8.0), NO_CHORD_BOUND));
}

TEST(ProtectingBallPlacerTest, CylinderProtectionMeetsCgalConditions)
{
    const TopoDS_Shape cylinder = BRepPrimAPI_MakeCylinder(3.0, 8.0).Shape();
    expectCgalProtectionConditions(
        protect(cylinder, Geometry3D::DiscretizationSettings3D(std::nullopt, std::numbers::pi * 2.0 / 20.0 + 0.01), NO_CHORD_BOUND));
}

TEST(ProtectingBallPlacerTest, BoxProtectionMeetsCgalConditions)
{
    const TopoDS_Shape box = BRepPrimAPI_MakeBox(4.0, 2.0, 1.0).Shape();
    expectCgalProtectionConditions(protect(box, Geometry3D::DiscretizationSettings3D(std::nullopt, std::numbers::pi / 8.0), NO_CHORD_BOUND));
}

// A seam twin must share its original edge's protected points, in reverse.
TEST(ProtectingBallPlacerTest, SeamTwinReusesItsOriginalsPointsReversed)
{
    const TopoDS_Shape cylinder = BRepPrimAPI_MakeCylinder(3.0, 8.0).Shape();
    const Readers::TopoDS_ShapeConverter converter(cylinder);
    auto discretization = BoundaryDiscretizer3D::discretize(
        converter.getGeometryCollection(), converter.getTopology(),
        Geometry3D::DiscretizationSettings3D(std::nullopt, std::numbers::pi * 2.0 / 20.0 + 0.01));
    ProtectingBallPlacer::place(*discretization, converter.getTopology(), converter.getGeometryCollection(),
                                {ProtectingBallPlacer::defaultMinimumSize(converter.getGeometryCollection().getBoundingBox()), NO_CHORD_BOUND});

    const auto& seams = converter.getTopology().getSeamCollection();
    const auto twins = seams.getSeamTwinEdgeIds();
    ASSERT_FALSE(twins.empty());
    for (const auto& twinId : twins)
    {
        auto twin = discretization->edgeIdToPointIndicesMap.at(twinId);
        std::reverse(twin.begin(), twin.end());
        EXPECT_EQ(twin, discretization->edgeIdToPointIndicesMap.at(seams.getOriginalEdgeId(twinId)));
    }
}

// The size function varies fiftyfold along the dense saddle's end parabolas:
// 1.33 at the corners, 0.028 at the apex. Interpolating between the corners
// ignored the apex and put balls of radius 0.8 there, too coarse for the
// surface to be recovered around them (OPE-186).
TEST(ProtectingBallPlacerTest, DenseSaddleBallsFollowTheSizeFunction)
{
    const Readers::TopoDS_ShapeConverter converter(TestSupport::buildSaddleSolid());
    const auto original = BoundaryDiscretizer3D::discretize(
        converter.getGeometryCollection(), converter.getTopology(),
        Geometry3D::DiscretizationSettings3D(std::nullopt, std::numbers::pi / 64.0));
    auto protection = *original;
    // Measured at most 1.14 once the placer follows the size function; ~28
    // at the apex before it did.
    constexpr double MAXIMUM_RADIUS_TO_SPACING = 1.5;
    auto weights =
        ProtectingBallPlacer::place(protection, converter.getTopology(), converter.getGeometryCollection(),
                                    {ProtectingBallPlacer::defaultMinimumSize(converter.getGeometryCollection().getBoundingBox()), NO_CHORD_BOUND})
            .weights;

    for (const auto& [edgeId, chain] : protection.edgeIdToPointIndicesMap)
    {
        const auto& originalChain = original->edgeIdToPointIndicesMap.at(edgeId);
        for (const size_t index : chain)
        {
            if (!weights.count(index))
                continue;
            const Point3D& point = protection.points[index];
            double spacing = std::numeric_limits<double>::max();
            double nearest = std::numeric_limits<double>::max();
            for (size_t i = 0; i + 1 < originalChain.size(); ++i)
            {
                const Point3D& a = original->points[originalChain[i]];
                const Point3D& b = original->points[originalChain[i + 1]];
                const double distance = std::min((point - a).norm(), (point - b).norm());
                if (distance < nearest)
                {
                    nearest = distance;
                    spacing = (b - a).norm();
                }
            }
            EXPECT_LE(std::sqrt(weights.at(index)), MAXIMUM_RADIUS_TO_SPACING * spacing)
                << "ball at " << point.transpose() << " on " << edgeId;
        }
    }
}

// A 10x10x10 box with a 6x6x9 pocket leaves a cap 1 mm thick. The pocket
// ceiling's edges lie 1 mm below the top face, so a ball wider than that
// reaches through the cap and the facets joining the two faces are exempt
// from the shape criteria.
TEST(ProtectingBallPlacerTest, BallsStayClearOfNonIncidentSurfaces)
{
    constexpr double CEILING_HEIGHT = 9.0;
    constexpr double CAP_THICKNESS = 1.0;

    auto box = BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shape();
    auto pocket = BRepPrimAPI_MakeBox(gp_Pnt(2.0, 2.0, 0.0), 6.0, 6.0, CEILING_HEIGHT).Shape();
    auto protection = protect(BRepAlgoAPI_Cut(box, pocket).Shape(),
                              Geometry3D::DiscretizationSettings3D(std::nullopt, std::numbers::pi / 8.0), NO_CHORD_BOUND);

    auto ceilingBallCount = 0;
    for (auto& [index, weight] : protection.weights)
    {
        if (std::abs(protection.discretization.points[index].z() - CEILING_HEIGHT) > 1e-9) continue;

        ++ceilingBallCount;
        EXPECT_LT(std::sqrt(weight), CAP_THICKNESS) << "ball at " << protection.discretization.points[index].transpose();
    }

    EXPECT_GT(ceilingBallCount, 0);
    expectCgalProtectionConditions(protection);
}

// The Z-fold's two parallel faces are 0.004 apart, so each fold curve lies
// that close to the face beyond the strip, which shares no corner with it:
// the surface cap is below the minimum size there, and only there.
TEST(ProtectingBallPlacerTest, ZFoldCurvesAreFlooredBySurfaceCap)
{
    // Both fold curves run along x within 0.014 of the x-axis.
    constexpr double FOLD_NEIGHBOURHOOD_RADIUS = 0.05;

    auto protection = protect(ExampleShapes3D::buildZFoldPrism(),
                              Geometry3D::DiscretizationSettings3D(std::nullopt, std::numbers::pi / 8.0), NO_CHORD_BOUND);

    EXPECT_FALSE(protection.flooredBySurfaceCap.empty());
    for (auto index : protection.flooredBySurfaceCap)
    {
        auto& point = protection.discretization.points[index];
        EXPECT_TRUE(protection.weights.contains(index));
        EXPECT_LT(std::hypot(point.y(), point.z()), FOLD_NEIGHBOURHOOD_RADIUS) << "ball at " << point.transpose();
    }
}

TEST(ProtectingBallPlacerTest, PlainBoxHasNoBallFlooredBySurfaceCap)
{
    auto protection = protect(BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shape(),
                              Geometry3D::DiscretizationSettings3D(std::nullopt, std::numbers::pi / 8.0), NO_CHORD_BOUND);

    EXPECT_TRUE(protection.flooredBySurfaceCap.empty());
}

// A pi/8 span of an R = 65 arc sags 1.25, while the surface beside it refines
// to a 0.1 sag. CGAL's approx_is_too_large check shrinks and repopulates any
// pair of neighbours whose chord strays further than that from the curve.

TEST(ProtectingBallPlacerTest, LargeArcSegmentsStayWithinChordTolerance)
{
    auto protection = protectLargeCylinder(CHORD_DEVIATION_TOLERANCE);
    auto sags = circleChordSags(protection);
    ASSERT_FALSE(sags.empty());
    for (size_t i = 0; i < sags.size(); ++i)
        EXPECT_LE(sags[i], CHORD_DEVIATION_TOLERANCE) << "chord " << i;
    expectCgalProtectionConditions(protection);
}

TEST(ProtectingBallPlacerTest, WithoutChordToleranceLargeArcSegmentsSagFurther)
{
    auto sags = circleChordSags(protectLargeCylinder(NO_CHORD_BOUND));
    ASSERT_FALSE(sags.empty());
    EXPECT_GT(std::ranges::max(sags), PI_OVER_8_SAG);
}

// A STEP file may leave a corner off its curves' ends, within its tolerance
// (0.174 on Flanged_Housing.step). A chord measured from the corner's own
// point strays half that offset from the curve however close its neighbour
// comes, so the chord check shrank the balls there to the minimum size. On
// straight edges it must flag nothing.
TEST(ProtectingBallPlacerTest, ChordCheckIgnoresCornerOffset)
{
    constexpr double CORNER_OFFSET = 0.3;
    auto box = BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shape();
    auto vertex = TopoDS::Vertex(TopExp_Explorer(box, TopAbs_VERTEX).Current());
    auto moved = BRep_Tool::Pnt(vertex).Translated(gp_Vec(1.0, 1.0, 1.0).Normalized() * CORNER_OFFSET);
    BRep_Builder().UpdateVertex(vertex, moved, CORNER_OFFSET);
    Geometry3D::DiscretizationSettings3D settings(std::nullopt, std::numbers::pi / 8.0);

    auto checked = protect(box, settings, CHORD_DEVIATION_TOLERANCE);
    EXPECT_EQ(checked.weights, protect(box, settings, NO_CHORD_BOUND).weights);
    expectCgalProtectionConditions(checked);
}

// The corner ball's chord along the arc sags about 0.035; shrinking the corner to
// meet a tighter tolerance let the line's and arc's balls shrink each other
// to the minimum size in the narrow gap between them.
TEST(ProtectingBallPlacerTest, ChordCheckKeepsTangentCornersWide)
{
    constexpr double TOLERANCE_BELOW_CORNER_SAG = 0.01;
    auto prism = buildTangentCornerPrism();
    Geometry3D::DiscretizationSettings3D settings(std::nullopt, std::numbers::pi / 8.0);

    auto checked = protect(prism, settings, TOLERANCE_BELOW_CORNER_SAG);
    auto unchecked = protect(prism, settings, NO_CHORD_BOUND);
    auto& points = checked.discretization.points;
    auto tangentCorners = 0;
    for (auto& [cornerId, index] : checked.discretization.cornerIdToPointIndexMap)
    {
        if (!isTangentCorner(points[index])) continue;
        ++tangentCorners;
        EXPECT_EQ(checked.weights.at(index), unchecked.weights.at(index)) << "tangent corner " << cornerId;
    }
    EXPECT_EQ(tangentCorners, 4);
    expectCgalProtectionConditions(checked);
}

// Neighbours overlap, so balls of radius r leave no segment longer than 2r.
TEST(ProtectingBallPlacerTest, MaximumRadiusBoundsSegments)
{
    constexpr double MAXIMUM_RADIUS = 0.5;
    auto protection = protect(BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shape(),
                              Geometry3D::DiscretizationSettings3D(std::nullopt, std::numbers::pi / 8.0), NO_CHORD_BOUND,
                              MAXIMUM_RADIUS);

    for (auto& [index, weight] : protection.weights)
        EXPECT_LE(std::sqrt(weight), MAXIMUM_RADIUS * (1.0 + 1e-9));
    auto& points = protection.discretization.points;
    for (auto& [index0, index1] : neighbours(protection.discretization))
        EXPECT_LE((points[index0] - points[index1]).norm(), 2.0 * MAXIMUM_RADIUS);
    expectCgalProtectionConditions(protection);
}

// Capping the tangent corners as well would let the line's and arc's balls
// shrink each other to the minimum size in the gap between them (OPE-218).
TEST(ProtectingBallPlacerTest, MaximumRadiusKeepsTangentCornersWide)
{
    constexpr double MAXIMUM_RADIUS = 0.5;
    auto minimumSize = ProtectingBallPlacer::defaultMinimumSize(
        Eigen::AlignedBox3d(Point3D(0.0, 0.0, 0.0), Point3D(TANGENT_PRISM_SIDE, TANGENT_PRISM_SIDE, TANGENT_PRISM_HEIGHT)));
    auto protection = protect(buildTangentCornerPrism(),
                              Geometry3D::DiscretizationSettings3D(std::nullopt, std::numbers::pi / 8.0), NO_CHORD_BOUND,
                              MAXIMUM_RADIUS);

    auto& points = protection.discretization.points;
    for (auto& [index, weight] : protection.weights)
        EXPECT_GT(std::sqrt(weight), 2.0 * minimumSize) << "ball at " << points[index].transpose();

    auto tangentCorners = 0;
    for (auto& [cornerId, index] : protection.discretization.cornerIdToPointIndexMap)
    {
        if (!isTangentCorner(points[index])) continue;
        ++tangentCorners;
        EXPECT_GT(std::sqrt(protection.weights.at(index)), MAXIMUM_RADIUS) << "tangent corner " << cornerId;
    }
    EXPECT_EQ(tangentCorners, 4);
    expectCgalProtectionConditions(protection);
}

// A notch smaller than the minimum size puts neighbouring corners closer
// together than that. Shrinking a ball to the distance to its neighbour took
// it below the minimum size, where a ball at that size hid it (OPE-300).
TEST(ProtectingBallPlacerTest, EdgesShorterThanMinimumSizeHideNoBall)
{
    constexpr double BOX_SIZE = 10.0;
    auto minimumSize = ProtectingBallPlacer::defaultMinimumSize(
        Eigen::AlignedBox3d(Point3D(0.0, 0.0, 0.0), Point3D(BOX_SIZE, BOX_SIZE, BOX_SIZE)));

    for (auto notchSize : {0.004, 0.008, 0.012})
    {
        SCOPED_TRACE("notch size " + std::to_string(notchSize));
        auto box = BRepPrimAPI_MakeBox(BOX_SIZE, BOX_SIZE, BOX_SIZE).Shape();
        auto notch = BRepPrimAPI_MakeBox(notchSize, notchSize, notchSize).Shape();
        auto protection = protect(BRepAlgoAPI_Cut(box, notch).Shape(),
                                  Geometry3D::DiscretizationSettings3D(std::nullopt, std::numbers::pi / 8.0), NO_CHORD_BOUND);

        for (auto& [index, weight] : protection.weights)
            EXPECT_GE(std::sqrt(weight), minimumSize * (1.0 - 1e-9))
                << "ball at " << protection.discretization.points[index].transpose();
        expectCgalProtectionConditions(protection, minimumSize);
    }
}

// On Flanged_Housing.step, edge_14 runs within 2.8e-5 of edge_113 with no
// corner shared -- within the file's own tolerance of 0.26 they touch. Repair
// shrank the balls there without bound, tripling their count each round, and
// never settled (OPE-249). It must stop at the minimum size instead.
TEST(ProtectingBallPlacerTouchingCurvesTest, SettlesAtMinimumSize)
{
    const Readers::StepReader3D reader(std::string(OPENLOOM_SOURCE_DIR) + "/src/Examples/3D/STEP/Flanged_Housing.step");
    const Readers::TopoDS_ShapeConverter converter(reader.getShape());
    auto discretization =
        BoundaryDiscretizer3D::discretize(converter.getGeometryCollection(), converter.getTopology(),
                                          Geometry3D::DiscretizationSettings3D(std::nullopt, std::numbers::pi / 8.0));

    auto minimumSize = ProtectingBallPlacer::defaultMinimumSize(converter.getGeometryCollection().getBoundingBox());

    auto balls = ProtectingBallPlacer::place(*discretization, converter.getTopology(),
                                             converter.getGeometryCollection(), {minimumSize, NO_CHORD_BOUND});
    Protection protection{std::move(*discretization), std::move(balls.weights), {}};
    expectCgalProtectionConditions(protection, minimumSize);
}
