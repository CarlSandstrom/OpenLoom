#include "Meshing/Core/3D/RCDT/ProtectingBallPlacer.h"
#include "Common/Exceptions/MeshException.h"

#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Geometry/3D/Base/IEdge3D.h"
#include "Meshing/Core/3D/General/BoundingBoxTree.h"
#include "Meshing/Core/3D/General/NonIncidentSurfaceDistance.h"
#include "Meshing/Data/3D/DiscretizationResult3D.h"
#include "Topology/SeamCollection.h"
#include "Topology/Topology3D.h"
#include "spdlog/spdlog.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace Meshing
{

namespace
{

// CGAL Mesh_3's constants (Protect_edges_sizing_field.h); DISTANCE_DIVISOR is
// public in the header.
constexpr int MAXIMUM_REPAIR_ROUNDS = 29;
constexpr std::size_t REEVALUATE_SIZE_ABOVE = 10;

// Beyond CGAL: neighbours along a curve sit this many radii apart, where CGAL
// spaces them one radius apart. Below 2 they still overlap, and above 1 neither
// centre lies inside the other's ball.
constexpr double NEIGHBOUR_SPACING_FACTOR = 1.8;

// A ball reaches at most half way to the nearest surface sharing no corner
// with it, so the facets of that surface stay clear of the ball.
constexpr double SURFACE_DISTANCE_DIVISOR = 2.0;

// The default minimum size, as a fraction of the model's bounding-box
// diagonal. The minimum size floors the surface cap -- a curve lying on a
// surface it shares no corner with (an invalid B-rep) would otherwise ask for
// balls of no size, and repair would never settle -- and is CGAL's
// minimal_size: no ball is placed smaller, and repair's shrink stops there,
// for two curves touching away from a corner (OPE-249).
constexpr double DEFAULT_MINIMUM_SIZE_FRACTION = 1e-3;

// A corner nearer a curve's end than this fraction of the curve's length is on
// it: evaluating a closed curve at its end lands ~1e-15 off its corner, and
// counting that as an offset flips the rounded ball count on symmetric models.
constexpr double OFF_CURVE_CORNER_FRACTION = 1e-9;

// Relative slack within which a ball's radius counts as sitting at its cap.
constexpr double AT_CAP_TOLERANCE = 1e-9;

/// One protecting ball on a curve, by arc length from the curve's start.
struct Ball
{
    double arc;
    Point3D point;
    double radius;
    double surfaceCapRadius; // from surfaceCapRadiusAt; may be below the minimum size
    std::string cornerId;    // empty for a ball inside the curve
    bool atMinimumSize = false;
    bool atTangentCorner = false;     // a corner where two of its curves are G1-tangent
    bool flooredBySurfaceCap = false; // the surface cap is below the minimum size here
};

/// The cap on a ball's radius from the surfaces sharing no corner with it.
struct SurfaceCap
{
    const NonIncidentSurfaceDistance* surfaceDistance;
    double floor;
};

/// The surface cap before the floor: half the distance from point to the
/// nearest surface sharing none of the named corners (a ball's own corner, or
/// the two ends of its curve).
double surfaceCapRadiusAt(const SurfaceCap& cap, const Point3D& point, const std::vector<std::string>& cornerIds)
{
    return cap.surfaceDistance->distance(point, cornerIds) / SURFACE_DISTANCE_DIVISOR;
}

/// radius, the surface cap at point, raised to the floor; warns when it is raised.
double flooredCap(const SurfaceCap& cap, const Point3D& point, double radius)
{
    if (radius >= cap.floor) return radius;
    spdlog::warn("ProtectingBallPlacer: a surface sharing no corner with the ball at ({}, {}, {}) is {} away; "
                 "its radius is floored at {}",
                 point.x(), point.y(), point.z(), radius * SURFACE_DISTANCE_DIVISOR, cap.floor);
    return cap.floor;
}

/// A point on a curve and the curve parameter it lies at.
struct CurvePoint
{
    double parameter;
    Point3D point;
};

/// A protected curve: its geometry, the size function read from the existing
/// discretization's spacing, the cap on any of its balls' radii, and its balls
/// in order from start to end.
struct Curve
{
    std::string edgeId;
    const Geometry3D::IEdge3D* edge;
    SurfaceCap cap;
    double maximumRadius;
    std::vector<std::string> cornerIds;
    double length;
    std::vector<double> sizeBreaks; // arc positions of the discretization's points
    std::vector<Ball> balls;
    // Every point asked for so far, by its exact arc: repair asks for the same
    // ones in every round, and finding the parameter of an arc is slow.
    mutable std::unordered_map<double, CurvePoint> pointsByArc;
};

const CurvePoint& curvePointAt(const Curve& curve, double arc)
{
    auto found = curve.pointsByArc.find(arc);
    if (found != curve.pointsByArc.end()) return found->second;

    auto [start, end] = curve.edge->getParameterBounds();
    auto parameter = curve.edge->getParameterAtArcLengthFraction(start, end, arc / curve.length);
    return curve.pointsByArc.emplace(arc, CurvePoint{parameter, curve.edge->getPoint(parameter)}).first->second;
}

double parameterAt(const Curve& curve, double arc)
{
    return curvePointAt(curve, arc).parameter;
}

Point3D pointAt(const Curve& curve, double arc)
{
    return curvePointAt(curve, arc).point;
}

/// The discretization's spacing at an arc position.
double discretizationSpacingAt(const Curve& curve, double arc)
{
    auto& breaks = curve.sizeBreaks;
    auto upper = std::upper_bound(breaks.begin(), breaks.end(), arc);
    auto segment = std::clamp<std::size_t>(upper - breaks.begin(), 1, breaks.size() - 1);
    return breaks[segment] - breaks[segment - 1];
}

/// The ball inside the curve at an arc position: its radius is wantedRadius, capped by
/// the maximum radius and the surfaces near it, and never below the minimum size.
Ball ballAt(const Curve& curve, double arc, double wantedRadius)
{
    auto point = pointAt(curve, arc);
    auto surfaceCapRadius = surfaceCapRadiusAt(curve.cap, point, curve.cornerIds);
    auto largestRadius = std::min(curve.maximumRadius, flooredCap(curve.cap, point, surfaceCapRadius));
    auto radius = std::max(std::min(wantedRadius, largestRadius), curve.cap.floor);
    return {.arc = arc, .point = point, .radius = radius, .surfaceCapRadius = surfaceCapRadius, .cornerId = {}};
}

/// The existing discretization's points along the curve, as arc positions
/// scaled so the last one is the curve's length.
std::vector<double> sizeBreaksOf(const std::vector<std::size_t>& chain,
                                 const std::vector<Point3D>& points,
                                 double length)
{
    std::vector<double> breaks{0.0};
    for (std::size_t i = 1; i < chain.size(); ++i)
        breaks.push_back(breaks.back() + (points[chain[i]] - points[chain[i - 1]]).norm());
    auto chordLength = breaks.back();
    for (double& value : breaks)
        value *= length / chordLength;
    return breaks;
}

/// ballCount balls between startBall and endBall (a nonzero count is bumped for
/// a gap wider than two radii, or for a closed loop's single ball), radii
/// growing linearly from the smaller end radius to the larger and each ball
/// spaced from the last by its own radius.
std::vector<Ball> spacedBalls(const Curve& curve,
                              const Ball& startBall,
                              const Ball& endBall,
                              bool closedLoop,
                              std::size_t ballCount)
{
    auto span = endBall.arc - startBall.arc;
    auto forward = startBall.radius <= endBall.radius;
    auto smallRadius = std::min(startBall.radius, endBall.radius);
    auto largeRadius = std::max(startBall.radius, endBall.radius);

    auto radiusIncrement = (largeRadius - smallRadius) / static_cast<double>(ballCount + 1);
    auto covered = smallRadius * static_cast<double>(ballCount + 1) +
                   static_cast<double>((ballCount + 1) * (ballCount + 2)) / 2.0 * radiusIncrement;
    auto fraction = span / covered;
    double step = smallRadius + radiusIncrement;
    double normalizedStep = fraction * step;
    double distance = normalizedStep;
    if (ballCount == 0 && span >= smallRadius + largeRadius)
    {
        ballCount = 1;
        step = smallRadius + (span - smallRadius - largeRadius) / 2.0;
        distance = step;
        normalizedStep = step;
    }
    else if (closedLoop && ballCount == 1)
    {
        ballCount = 2;
        step = span / 3.0;
        distance = step;
        normalizedStep = step;
    }

    std::vector<Ball> balls;
    for (std::size_t i = 1; i <= ballCount; ++i)
    {
        auto arc = forward ? startBall.arc + distance : endBall.arc - distance;
        auto interpolatedRadius = smallRadius + distance / span * (largeRadius - smallRadius);
        balls.push_back(ballAt(curve, arc, std::min(normalizedStep, interpolatedRadius)));
        if (radiusIncrement > 0.0)
        {
            step += radiusIncrement;
            normalizedStep = fraction * step;
        }
        distance += normalizedStep;
    }
    if (!forward)
        std::reverse(balls.begin(), balls.end());
    return balls;
}

/// CGAL's insert_balls: the balls strictly between startBall and endBall
/// (startBall.arc < endBall.arc), in increasing arc order.
std::vector<Ball> insertBalls(const Curve& curve, const Ball& startBall, const Ball& endBall, bool closedLoop)
{
    auto span = endBall.arc - startBall.arc;
    if (span <= 0.0)
        return {};
    auto smallRadius = std::min(startBall.radius, endBall.radius);
    auto largeRadius = std::max(startBall.radius, endBall.radius);
    auto estimate = std::ceil(2.0 * (span - NEIGHBOUR_SPACING_FACTOR * largeRadius) /
                              (NEIGHBOUR_SPACING_FACTOR * (smallRadius + largeRadius)));
    std::size_t ballCount = estimate > 0.0 ? static_cast<std::size_t>(estimate) : 0;
    // A gap this short is never split at its midpoint, and sizing a ball there
    // is slow. spacedBalls may still place one ball.
    if (ballCount == 0) return spacedBalls(curve, startBall, endBall, closedLoop, ballCount);

    // Place a ball at the midpoint with the local size first, so the size
    // function is followed instead of interpolated between the ends: CGAL
    // does so for a long run; it must also happen wherever interpolation
    // would oversize the middle. CGAL's sizing fields vary slowly, but a
    // spacing read off an angle-based discretization does not -- on the dense
    // saddle's end parabolas it falls from 1.33 at the corners to 0.028 at
    // the apex, and interpolating between the corners put balls of radius
    // 0.8 there (OPE-186). The midpoint must lie outside both end balls, or
    // its ball would be hidden.
    auto middleArc = startBall.arc + span / 2.0;
    auto middle = ballAt(curve, middleArc, discretizationSpacingAt(curve, middleArc));
    auto oversizedMiddle = middle.radius < (smallRadius + largeRadius) / 2.0 &&
                           (middle.point - startBall.point).norm() > startBall.radius &&
                           (middle.point - endBall.point).norm() > endBall.radius;
    if (ballCount < REEVALUATE_SIZE_ABOVE && !oversizedMiddle)
        return spacedBalls(curve, startBall, endBall, closedLoop, ballCount);

    auto balls = insertBalls(curve, startBall, middle, false);
    balls.push_back(middle);
    auto second = insertBalls(curve, middle, endBall, false);
    balls.insert(balls.end(), second.begin(), second.end());
    return balls;
}

/// The ball at the end of a curve at arc (0 or its length): its corner's, with
/// the radius it reaches along the curve. Within a STEP file's tolerance a
/// corner may sit off the curve's end -- 0.174 on Flanged_Housing.step -- and
/// the ball then covers the curve only out to its radius less that offset.
/// Spacing against that radius keeps the corner overlapping its neighbour,
/// whose distance from the corner is at most its arc plus the offset (OPE-250).
Ball cornerBall(const Curve& curve, const std::string& cornerId, double arc, const std::map<std::string, Ball>& corners)
{
    Ball ball = corners.at(cornerId);
    ball.arc = arc;
    auto offset = (pointAt(curve, arc) - ball.point).norm();
    if (offset > OFF_CURVE_CORNER_FRACTION * curve.length)
        ball.radius = std::max(ball.radius - offset, 0.0);
    return ball;
}

/// The curve's balls end to end, corners included.
std::vector<Ball> withCorners(const Curve& curve,
                              const std::string& startCorner,
                              const std::string& endCorner,
                              const std::map<std::string, Ball>& corners)
{
    std::vector<Ball> all{cornerBall(curve, startCorner, 0.0, corners)};
    all.insert(all.end(), curve.balls.begin(), curve.balls.end());
    all.push_back(cornerBall(curve, endCorner, curve.length, corners));
    return all;
}

/// Adds balls wherever two neighbours along the curve no longer overlap
/// (arc length beyond the sum of their radii -- CGAL's sufficient condition).
/// Returns whether any were added.
bool repopulate(Curve& curve,
                const std::string& startCorner,
                const std::string& endCorner,
                const std::map<std::string, Ball>& corners)
{
    auto all = withCorners(curve, startCorner, endCorner, corners);
    auto closedLoop = startCorner == endCorner;
    std::vector<Ball> interior;
    bool added = false;
    for (std::size_t i = 0; i + 1 < all.size(); ++i)
    {
        if (i > 0)
            interior.push_back(all[i]);
        if (all[i + 1].arc - all[i].arc <= all[i].radius + all[i + 1].radius)
            continue;
        auto filler = insertBalls(curve, all[i], all[i + 1], closedLoop && all.size() == 2);
        interior.insert(interior.end(), filler.begin(), filler.end());
        added = added || !filler.empty();
    }
    curve.balls = std::move(interior);
    return added;
}

struct CurveEnds
{
    std::string startCorner;
    std::string endCorner;
};

/// A handle on one ball: a corner, or a ball inside a curve.
struct BallReference
{
    std::string cornerId;
    std::size_t curve = 0;
    std::size_t index = 0;
};

using BallEntry = std::pair<BallReference, Ball*>;

std::string ballKey(const BallReference& reference)
{
    return reference.cornerId.empty() ?
               "c" + std::to_string(reference.curve) + ":" + std::to_string(reference.index) :
               "v" + reference.cornerId;
}

/// Every ball, corners first, then each curve's in order.
std::vector<BallEntry> collectBalls(std::vector<Curve>& curves, std::map<std::string, Ball>& corners)
{
    std::vector<BallEntry> balls;
    for (auto& [cornerId, ball] : corners)
        balls.push_back({{cornerId, 0, 0}, &ball});
    for (std::size_t curveIndex = 0; curveIndex < curves.size(); ++curveIndex)
        for (std::size_t i = 0; i < curves[curveIndex].balls.size(); ++i)
            balls.push_back({{"", curveIndex, i}, &curves[curveIndex].balls[i]});
    return balls;
}

/// A ball on a curve and its arc length along that curve.
struct ChainLink
{
    BallReference ball;
    double arc = 0.0;
};

/// One curve's balls in order, its start and end corners included; each
/// corner takes the arc of the curve end it closes.
std::vector<ChainLink> curveChain(const std::vector<Curve>& curves,
                                  const std::vector<CurveEnds>& ends,
                                  std::size_t curveIndex)
{
    auto& curve = curves[curveIndex];
    std::vector<ChainLink> chain{{{ends[curveIndex].startCorner, 0, 0}, 0.0}};
    for (std::size_t i = 0; i < curve.balls.size(); ++i)
        chain.push_back({{"", curveIndex, i}, curve.balls[i].arc});
    chain.push_back({{ends[curveIndex].endCorner, 0, 0}, curve.length});
    return chain;
}

/// Neighbours: consecutive along a curve, corners included, as pairs of ball keys.
std::set<std::pair<std::string, std::string>> neighbourKeys(const std::vector<Curve>& curves,
                                                            const std::vector<CurveEnds>& ends)
{
    std::set<std::pair<std::string, std::string>> neighbours;
    for (std::size_t curveIndex = 0; curveIndex < curves.size(); ++curveIndex)
    {
        auto chain = curveChain(curves, ends, curveIndex);
        for (std::size_t i = 0; i + 1 < chain.size(); ++i)
            neighbours.insert(std::minmax(ballKey(chain[i].ball), ballKey(chain[i + 1].ball)));
    }
    return neighbours;
}

/// CGAL's approx_is_too_large. For each ball, the smallest distance /
/// DISTANCE_DIVISOR to a neighbour on its curve when their chord's midpoint
/// lies further than chordDeviationTolerance from the curve at their mid-arc;
/// infinity if no such neighbour. A chord ends at its curve's end, not at a
/// corner off it (OPE-250): no neighbour comes close enough to bring that
/// chord within half the offset.
/// A chord from a G1-tangent corner is not checked: it spans at least the
/// corner's radius, and shrinking the corner to meet a tolerance below that
/// chord's sag pulls the tangent curves' balls into the narrow gap between
/// the curves, where they shrink each other to the minimum size (OPE-218).
std::vector<double> chordDeviationShrinkTargets(const std::vector<BallEntry>& balls,
                                                const std::vector<Curve>& curves,
                                                const std::vector<CurveEnds>& ends,
                                                double chordDeviationTolerance)
{
    std::vector<double> targets(balls.size(), std::numeric_limits<double>::infinity());

    std::map<std::string, std::size_t> indexOf;
    for (std::size_t i = 0; i < balls.size(); ++i)
        indexOf[ballKey(balls[i].first)] = i;

    for (std::size_t curveIndex = 0; curveIndex < curves.size(); ++curveIndex)
    {
        auto& curve = curves[curveIndex];
        auto chordEnd = [&](const ChainLink& link, std::size_t index) -> Point3D
        { return link.ball.cornerId.empty() ? balls[index].second->point : pointAt(curve, link.arc); };

        auto chain = curveChain(curves, ends, curveIndex);
        for (std::size_t i = 0; i + 1 < chain.size(); ++i)
        {
            auto index0 = indexOf.at(ballKey(chain[i].ball));
            auto index1 = indexOf.at(ballKey(chain[i + 1].ball));
            if (balls[index0].second->atTangentCorner || balls[index1].second->atTangentCorner) continue;
            Point3D chordMiddle = (chordEnd(chain[i], index0) + chordEnd(chain[i + 1], index1)) / 2.0;
            auto middleArc = (chain[i].arc + chain[i + 1].arc) / 2.0;
            if ((chordMiddle - pointAt(curve, middleArc)).norm() <= chordDeviationTolerance)
                continue;
            auto target = (balls[index1].second->point - balls[index0].second->point).norm() / ProtectingBallPlacer::DISTANCE_DIVISOR;
            targets[index0] = std::min(targets[index0], target);
            targets[index1] = std::min(targets[index1], target);
        }
    }
    return targets;
}

/// A tree over the balls' bounding boxes, by index in balls.
BoundingBoxTree treeOverBalls(const std::vector<BallEntry>& balls)
{
    std::vector<Eigen::AlignedBox3d> boxes;
    for (auto& [reference, ball] : balls)
    {
        Point3D reach = Point3D::Constant(ball->radius);
        boxes.emplace_back(ball->point - reach, ball->point + reach);
    }
    return BoundingBoxTree(boxes);
}

/// One shrink pass over every intersecting pair of non-neighbours and every
/// pair chordDeviationTarget flags, all against the radii as they stood at the
/// start. Returns whether any radius changed.
///
/// CGAL's minimal_size: a ball a non-neighbour would shrink below minimumSize
/// gets exactly minimumSize instead and is not shrunk by a non-neighbour or
/// the chord check again. Without it, two curves that touch away from a corner
/// shrink each other's balls without bound and repair never settles (OPE-249).
/// The radius is exact, not merely floored, so that balls at it all weigh the
/// same and none hides another. That holds only while no ball is smaller, so
/// no shrink goes below minimumSize (OPE-300).
bool shrinkConflictingBalls(const std::vector<BallEntry>& balls,
                            const std::set<std::pair<std::string, std::string>>& neighbours,
                            const std::vector<double>& chordDeviationTarget,
                            double minimumSize)
{
    std::vector<double> newRadius;
    auto shrinkTarget = chordDeviationTarget;
    for (auto& entry : balls)
        newRadius.push_back(entry.second->radius);
    auto ballTree = treeOverBalls(balls);
    for (std::size_t i = 0; i < balls.size(); ++i)
    {
        auto& ball0 = *balls[i].second;
        // The boxes include the other balls' radii, so this finds every ball that meets ball0.
        auto searchRadius = ball0.radius;
        ballTree.visitWithin(ball0.point, searchRadius, [&](std::size_t j)
                             {
            if (j <= i) return;
            auto& ball1 = *balls[j].second;
            auto distance = (ball0.point - ball1.point).norm();
            if (distance >= ball0.radius + ball1.radius) return;
            if (neighbours.count(std::minmax(ballKey(balls[i].first), ballKey(balls[j].first))))
            {
                // Beyond CGAL: a neighbour inside the other's ball is
                // hidden. CGAL's slowly varying sizing never makes one;
                // following a size function that varies fiftyfold along
                // a curve can, next to a large corner ball. Shrinking the
                // larger ball to their distance unhides the smaller and
                // keeps the two overlapping. When they are closer than
                // minimumSize, successive rounds bring both down to it, and
                // of two equal balls neither hides the other.
                auto larger = ball0.radius >= ball1.radius ? i : j;
                if (distance < std::max(ball0.radius, ball1.radius))
                    newRadius[larger] = std::min(newRadius[larger], std::max(distance, minimumSize));
                return;
            }
            shrinkTarget[i] = std::min(shrinkTarget[i], distance / ProtectingBallPlacer::DISTANCE_DIVISOR);
            shrinkTarget[j] = std::min(shrinkTarget[j], distance / ProtectingBallPlacer::DISTANCE_DIVISOR); });
    }

    bool changed = false;
    for (std::size_t i = 0; i < balls.size(); ++i)
    {
        auto& ball = *balls[i].second;
        auto radius = newRadius[i];
        if (!ball.atMinimumSize && shrinkTarget[i] < minimumSize)
        {
            radius = minimumSize;
            ball.atMinimumSize = true;
        }
        else if (!ball.atMinimumSize)
            radius = std::min(radius, shrinkTarget[i]);
        changed = changed || radius != ball.radius;
        ball.radius = radius;
    }
    return changed;
}

/// CGAL's refine_balls: shrink intersecting non-neighbours and neighbours whose
/// chord strays too far from their curve, repopulate gaps, repeat. Returns the
/// number of rounds that changed something.
int repairBalls(std::vector<Curve>& curves,
                const std::vector<CurveEnds>& ends,
                std::map<std::string, Ball>& corners,
                double minimumSize,
                double chordDeviationTolerance)
{
    for (int round = 0; round < MAXIMUM_REPAIR_ROUNDS; ++round)
    {
        auto balls = collectBalls(curves, corners);
        auto neighbours = neighbourKeys(curves, ends);
        auto chordDeviationTarget = chordDeviationShrinkTargets(balls, curves, ends, chordDeviationTolerance);
        bool shrunk = shrinkConflictingBalls(balls, neighbours, chordDeviationTarget, minimumSize);

        bool repopulated = false;
        for (std::size_t curveIndex = 0; curveIndex < curves.size(); ++curveIndex)
            repopulated = repopulate(curves[curveIndex], ends[curveIndex].startCorner,
                                     ends[curveIndex].endCorner, corners) ||
                          repopulated;

        if (!shrunk && !repopulated)
            return round;
    }
    spdlog::warn("ProtectingBallPlacer: repair did not settle in {} rounds", MAXIMUM_REPAIR_ROUNDS);
    return MAXIMUM_REPAIR_ROUNDS;
}

// Beyond CGAL (OPE-218): two curves meeting at a corner with the same
// away-from-corner tangent direction (to within TANGENT_COSINE) are G1-
// tangent there -- a straight-to-arc or arc-to-arc transition with no
// turning angle to size a corner against. Their separation then grows only
// quadratically with arc length (gap(s) ~= |kappaA - kappaB| / 2 * s^2), so
// repairBalls' shrink-on-conflict never converges: each round's smaller
// radius places the next ball closer to the corner, where the quadratic gap
// has shrunk faster than the radius did. The fix is a floor, not a cap --
// size the corner ball so it already reaches past the point where two
// cornerSize-radius balls, one on each curve, stop conflicting.
constexpr double TANGENT_COSINE = 0.9848; // cos(10 degrees)

/// Unit tangent direction and curvature of `curve` at the end identified by
/// `atStart`, direction oriented away from that end's corner.
struct CornerTangent
{
    Vector3D direction;
    double curvature;
};

CornerTangent cornerTangentOf(const Curve& curve, bool atStart)
{
    auto arc = atStart ? 0.0 : curve.length;
    auto parameter = parameterAt(curve, arc);
    Vector3D direction = curve.edge->getTangent(parameter).normalized();
    if (!atStart)
        direction = -direction;
    return {direction, curve.edge->getCurvature(parameter)};
}

/// The largest corner radius any G1-tangent pair of curves at `cornerId`
/// demands (0 if none are tangent there). See the comment above.
/// `cornerCurves` indexes the curves ending there, a closed one once.
double tangentCornerFloor(const std::string& cornerId,
                          const std::vector<std::size_t>& cornerCurves,
                          const std::vector<Curve>& curves,
                          const std::vector<CurveEnds>& ends,
                          double cornerSize)
{
    std::vector<CornerTangent> tangents;
    for (auto curveIndex : cornerCurves)
    {
        if (ends[curveIndex].startCorner == cornerId)
            tangents.push_back(cornerTangentOf(curves[curveIndex], true));
        if (ends[curveIndex].endCorner == cornerId)
            tangents.push_back(cornerTangentOf(curves[curveIndex], false));
    }

    double floor = 0.0;
    for (std::size_t i = 0; i < tangents.size(); ++i)
        for (std::size_t j = i + 1; j < tangents.size(); ++j)
        {
            if (tangents[i].direction.dot(tangents[j].direction) < TANGENT_COSINE)
                continue;
            // Smaller curvatureGap means slower separation, so a larger
            // floor -- including the curvatureGap == 0 limit (equal-radius
            // fillets forming a G2-tangent corner), where no finite radius
            // satisfies this second-order bound at all: IEEE-754 division
            // by zero gives +infinity here (cornerSize > 0), which the
            // nearest-corner cap on the call site then clamps down to the
            // best available radius rather than silently applying no floor.
            auto curvatureGap = std::abs(tangents[i].curvature - tangents[j].curvature);
            floor = std::max(floor, std::sqrt(4.0 * cornerSize / curvatureGap));
        }
    return floor;
}

/// The distance from each corner to the nearest other one, by corner id; the
/// largest double for the only corner.
std::map<std::string, double> nearestOtherCornerDistances(const DiscretizationResult3D& discretization)
{
    std::vector<std::string> cornerIds;
    std::vector<Point3D> points;
    std::vector<Eigen::AlignedBox3d> boxes;
    for (auto& [cornerId, pointIndex] : discretization.cornerIdToPointIndexMap)
    {
        cornerIds.push_back(cornerId);
        points.push_back(discretization.points[pointIndex]);
        boxes.emplace_back(points.back());
    }
    BoundingBoxTree cornerTree(boxes);

    std::map<std::string, double> distances;
    for (std::size_t index = 0; index < cornerIds.size(); ++index)
    {
        double nearest = std::numeric_limits<double>::max();
        cornerTree.visitWithin(points[index], nearest, [&](std::size_t otherIndex)
                               {
            if (otherIndex != index) nearest = std::min(nearest, (points[otherIndex] - points[index]).norm()); });
        distances[cornerIds[index]] = nearest;
    }
    return distances;
}

/// Corner radius: the size at the corner (the smallest adjacent discretization
/// segment of its curves, at most maximumRadius), raised to tangentCornerFloor
/// when a tangent curve pair demands more room (OPE-218), then capped at a
/// third of the nearest other corner and by the surfaces not containing it.
std::map<std::string, Ball> placeCorners(const std::vector<Curve>& curves,
                                         const std::vector<CurveEnds>& ends,
                                         const DiscretizationResult3D& discretization,
                                         const SurfaceCap& cap,
                                         double maximumRadius)
{
    std::map<std::string, double> size;
    std::map<std::string, std::vector<std::size_t>> curvesAtCorner;
    for (std::size_t curveIndex = 0; curveIndex < curves.size(); ++curveIndex)
    {
        auto& breaks = curves[curveIndex].sizeBreaks;
        auto first = breaks[1] - breaks[0];
        auto last = breaks[breaks.size() - 1] - breaks[breaks.size() - 2];
        for (auto& [cornerId, value] : {std::make_pair(ends[curveIndex].startCorner, first),
                                        std::make_pair(ends[curveIndex].endCorner, last)})
        {
            auto& cornerSize = size.try_emplace(cornerId, maximumRadius).first->second;
            cornerSize = std::min(cornerSize, value);
        }
        curvesAtCorner[ends[curveIndex].startCorner].push_back(curveIndex);
        if (ends[curveIndex].endCorner != ends[curveIndex].startCorner)
            curvesAtCorner[ends[curveIndex].endCorner].push_back(curveIndex);
    }

    auto nearestCornerDistances = nearestOtherCornerDistances(discretization);

    std::map<std::string, Ball> corners;
    for (auto& [cornerId, cornerSize] : size)
    {
        auto& point = discretization.points[discretization.cornerIdToPointIndexMap.at(cornerId)];
        auto floor = tangentCornerFloor(cornerId, curvesAtCorner.at(cornerId), curves, ends, cornerSize);
        auto surfaceCapRadius = surfaceCapRadiusAt(cap, point, {cornerId});
        auto largestRadius = std::min(nearestCornerDistances.at(cornerId) / 3.0, flooredCap(cap, point, surfaceCapRadius));
        auto radius = std::max(std::min(std::max(cornerSize, floor), largestRadius), cap.floor);
        corners[cornerId] = {.arc = 0.0,
                             .point = point,
                             .radius = radius,
                             .surfaceCapRadius = surfaceCapRadius,
                             .cornerId = cornerId,
                             .atTangentCorner = floor > 0.0};
    }
    return corners;
}

/// Marks every ball, corners included, whose surface cap is below the floor,
/// and returns how many balls the surface cap is holding down.
std::size_t markBallsAtSurfaceCap(std::vector<Curve>& curves, std::map<std::string, Ball>& corners, const SurfaceCap& cap)
{
    auto atCap = [&](Ball& ball)
    {
        ball.flooredBySurfaceCap = ball.surfaceCapRadius < cap.floor;
        return ball.radius >= flooredCap(cap, ball.point, ball.surfaceCapRadius) * (1.0 - AT_CAP_TOLERANCE);
    };

    std::size_t count = 0;
    for (auto& [cornerId, ball] : corners)
        count += atCap(ball) ? 1 : 0;
    for (auto& curve : curves)
        for (auto& ball : curve.balls)
            count += atCap(ball) ? 1 : 0;
    return count;
}

/// How many balls, corners included, repair stopped at their minimum size.
std::size_t countBallsAtMinimumSize(const std::vector<Curve>& curves, const std::map<std::string, Ball>& corners)
{
    std::size_t count = 0;
    for (auto& [cornerId, ball] : corners)
        count += ball.atMinimumSize ? 1 : 0;
    for (auto& curve : curves)
        count += std::ranges::count_if(curve.balls, [](const Ball& ball)
                                       { return ball.atMinimumSize; });
    return count;
}

/// How many segments between neighbouring balls are longer than maximumLength.
std::size_t countSegmentsLongerThan(double maximumLength,
                                    const std::vector<Curve>& curves,
                                    const std::vector<CurveEnds>& ends,
                                    const std::map<std::string, Ball>& corners)
{
    std::size_t count = 0;
    for (std::size_t curveIndex = 0; curveIndex < curves.size(); ++curveIndex)
    {
        auto balls = withCorners(curves[curveIndex], ends[curveIndex].startCorner, ends[curveIndex].endCorner, corners);
        for (std::size_t i = 0; i + 1 < balls.size(); ++i)
            count += (balls[i + 1].point - balls[i].point).norm() > maximumLength ? 1 : 0;
    }
    return count;
}

/// The discretization restricted to what protection leaves alone: corners and
/// the edges that are neither protected nor seam twins.
DiscretizationResult3D keepUnprotected(const DiscretizationResult3D& discretization,
                                       const std::set<std::string>& protectedEdges,
                                       const Topology3D::SeamCollection& seams)
{
    std::set<std::size_t> kept;
    for (auto& [cornerId, index] : discretization.cornerIdToPointIndexMap)
        kept.insert(index);
    for (auto& [edgeId, chain] : discretization.edgeIdToPointIndicesMap)
        if (!protectedEdges.count(edgeId) && !seams.isSeamTwin(edgeId))
            kept.insert(chain.begin(), chain.end());

    DiscretizationResult3D result;
    std::map<std::size_t, std::size_t> newIndexOf;
    for (auto index : kept)
    {
        newIndexOf[index] = result.points.size();
        result.points.push_back(discretization.points[index]);
        result.geometryIds.push_back(discretization.geometryIds[index]);
        result.edgeParameters.push_back(discretization.edgeParameters[index]);
    }
    for (auto& [cornerId, index] : discretization.cornerIdToPointIndexMap)
        result.cornerIdToPointIndexMap[cornerId] = newIndexOf.at(index);
    for (auto& [edgeId, chain] : discretization.edgeIdToPointIndicesMap)
        if (!protectedEdges.count(edgeId) && !seams.isSeamTwin(edgeId))
            for (auto index : chain)
                result.edgeIdToPointIndicesMap[edgeId].push_back(newIndexOf.at(index));
    return result;
}

/// Each seam twin gets its original edge's points in reverse.
void reverseSeamTwins(DiscretizationResult3D& result, const Topology3D::SeamCollection& seams)
{
    for (auto& twinId : seams.getSeamTwinEdgeIds())
    {
        auto original = result.edgeIdToPointIndicesMap.find(seams.getOriginalEdgeId(twinId));
        if (original != result.edgeIdToPointIndicesMap.end())
            result.edgeIdToPointIndicesMap[twinId] = {original->second.rbegin(), original->second.rend()};
    }
}

/// Rebuilds discretization: kept points (corners, degenerate edges) first,
/// then every protected curve's new interior points. Returns the balls by new
/// index.
ProtectingBalls rebuild(DiscretizationResult3D& discretization,
                        const std::vector<Curve>& curves,
                        const std::vector<CurveEnds>& ends,
                        const std::map<std::string, Ball>& corners,
                        const Topology3D::Topology3D& topology)
{
    std::set<std::string> protectedEdges;
    for (auto& curve : curves)
        protectedEdges.insert(curve.edgeId);
    auto& seams = topology.getSeamCollection();

    auto result = keepUnprotected(discretization, protectedEdges, seams);

    ProtectingBalls balls;
    auto add = [&](std::size_t index, const Ball& ball)
    {
        balls.weights[index] = ball.radius * ball.radius;
        if (ball.flooredBySurfaceCap) balls.flooredBySurfaceCap.insert(index);
    };
    for (auto& [cornerId, ball] : corners)
        add(result.cornerIdToPointIndexMap.at(cornerId), ball);
    for (std::size_t curveIndex = 0; curveIndex < curves.size(); ++curveIndex)
    {
        auto& chain = result.edgeIdToPointIndicesMap[curves[curveIndex].edgeId];
        chain.push_back(result.cornerIdToPointIndexMap.at(ends[curveIndex].startCorner));
        for (auto& ball : curves[curveIndex].balls)
        {
            add(result.points.size(), ball);
            chain.push_back(result.points.size());
            result.points.push_back(ball.point);
            result.geometryIds.push_back({curves[curveIndex].edgeId});
            result.edgeParameters.push_back({parameterAt(curves[curveIndex], ball.arc)});
        }
        chain.push_back(result.cornerIdToPointIndexMap.at(ends[curveIndex].endCorner));
    }
    reverseSeamTwins(result, seams);
    discretization = std::move(result);
    return balls;
}

} // namespace

double ProtectingBallPlacer::defaultMinimumSize(const Eigen::AlignedBox3d& boundingBox)
{
    if (boundingBox.isEmpty())
    {
        OPENLOOM_THROW_CODE(OpenLoom::MeshException,
                            OpenLoom::MeshException::ErrorCode::INVALID_OPERATION,
                            "ProtectingBallPlacer::defaultMinimumSize: the model's bounding box is empty");
    }
    return DEFAULT_MINIMUM_SIZE_FRACTION * boundingBox.diagonal().norm();
}

ProtectingBalls ProtectingBallPlacer::place(DiscretizationResult3D& discretization,
                                            const Topology3D::Topology3D& topology,
                                            const Geometry3D::GeometryCollection3D& geometry,
                                            const ProtectingBallBounds& bounds)
{
    NonIncidentSurfaceDistance surfaceDistance(geometry, topology);
    SurfaceCap cap{&surfaceDistance, bounds.minimumRadius};

    std::vector<Curve> curves;
    std::vector<CurveEnds> ends;
    for (auto& [edgeId, chain] : discretization.edgeIdToPointIndicesMap)
    {
        if (topology.getSeamCollection().isSeamTwin(edgeId))
            continue;
        auto edge = geometry.getEdge(edgeId);
        if (!edge || edge->isDegenerate() || chain.size() < 2)
            continue;
        auto& topologyEdge = topology.getEdge(edgeId);
        auto length = edge->getLength();
        curves.push_back({.edgeId = edgeId,
                          .edge = edge,
                          .cap = cap,
                          .maximumRadius = bounds.maximumRadius,
                          .cornerIds = {topologyEdge.getStartCornerId(), topologyEdge.getEndCornerId()},
                          .length = length,
                          .sizeBreaks = sizeBreaksOf(chain, discretization.points, length),
                          .balls = {},
                          .pointsByArc = {}});
        ends.push_back({topologyEdge.getStartCornerId(), topologyEdge.getEndCornerId()});
    }

    auto corners = placeCorners(curves, ends, discretization, cap, bounds.maximumRadius);
    for (std::size_t curveIndex = 0; curveIndex < curves.size(); ++curveIndex)
    {
        auto& curve = curves[curveIndex];
        auto closedLoop = ends[curveIndex].startCorner == ends[curveIndex].endCorner;
        curve.balls = insertBalls(curve, cornerBall(curve, ends[curveIndex].startCorner, 0.0, corners),
                                  cornerBall(curve, ends[curveIndex].endCorner, curve.length, corners), closedLoop);
    }
    auto rounds = repairBalls(curves, ends, corners, bounds.minimumRadius, bounds.chordDeviationTolerance);

    std::size_t curvePoints = 0;
    for (auto& curve : curves)
        curvePoints += curve.balls.size();
    auto ballsAtSurfaceCap = markBallsAtSurfaceCap(curves, corners, cap);
    spdlog::info("ProtectingBallPlacer: {} corners, {} curve points on {} curves after {} repair rounds, "
                 "{} balls at their surface cap, {} at their minimum size",
                 corners.size(), curvePoints, curves.size(), rounds, ballsAtSurfaceCap,
                 countBallsAtMinimumSize(curves, corners));
    auto maximumLength = 2.0 * bounds.maximumRadius;
    if (auto longSegments = countSegmentsLongerThan(maximumLength, curves, ends, corners); longSegments > 0)
        spdlog::info("ProtectingBallPlacer: {} curve segments are longer than twice the maximum ball radius {}",
                     longSegments, bounds.maximumRadius);
    return rebuild(discretization, curves, ends, corners, topology);
}

} // namespace Meshing
