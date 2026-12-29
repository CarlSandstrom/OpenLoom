#pragma once

#include "Common/Types.h"

#include <cstddef>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace Geometry3D
{
class GeometryCollection3D;
} // namespace Geometry3D

namespace Topology3D
{
class Topology3D;
} // namespace Topology3D

namespace Meshing
{
struct DiscretizationResult3D;
} // namespace Meshing

namespace Meshing
{

/// What ProtectingBallPlacer::place() returns, by discretization index.
struct ProtectingBalls
{
    /// The weight (squared radius) of every protected point.
    std::unordered_map<std::size_t, double> weights;

    /// The balls whose surface cap -- half the distance to the nearest
    /// surface sharing no corner with them -- is below the minimum size, so
    /// they are held at that size instead.
    std::unordered_set<std::size_t> flooredBySurfaceCap;
};

/// The bounds ProtectingBallPlacer::place() keeps the balls within.
struct ProtectingBallBounds
{
    /// No ball's radius is below this: the "minimum size" of place(), CGAL's
    /// minimal_size.
    double minimumRadius;

    /// How far the chord between two neighbouring balls may stray from their
    /// curve; infinity for no bound.
    double chordDeviationTolerance = std::numeric_limits<double>::infinity();

    /// No ball's radius exceeds this, so no curve segment is longer than twice
    /// it, except at a corner where two curves are G1-tangent; infinity for no
    /// bound. Must not be below minimumRadius.
    double maximumRadius = std::numeric_limits<double>::infinity();
};

/**
 * @brief Places the protected points and ball radii on every CAD corner and
 * curve the way CGAL Mesh_3 does (Protect_edges_sizing_field): the protection
 * used by the CGAL-style refinement path (OPE-186).
 *
 *  - Corners: radius from the size function, capped at a third of the
 *    distance to the nearest other corner so corner balls stay disjoint, and
 *    raised (OPE-218) when two curves leave the corner in the same tangent
 *    direction -- their separation grows only quadratically with arc length,
 *    so the corner ball must be large enough to clear that G1-tangent zone
 *    in one step rather than shrinking into it.
 *  - Curves (insert_balls): between two balls of radii sp <= sq a curve
 *    distance d apart, n = round(2(d - sq) / (sp + sq)) balls whose radii grow
 *    linearly from sp to sq, each spaced from the last by its own radius. A
 *    long run is split at its midpoint with the local size first, so the size
 *    function is followed rather than interpolated between the curve's ends.
 *  - Repair (refine_balls): two balls that intersect without being
 *    neighbours on a curve are both shrunk to at most their distance / 2.1,
 *    and neighbours that no longer overlap along the curve are repopulated
 *    between; repeated until nothing changes, at most 29 rounds. Beyond
 *    CGAL, a ball covering its neighbour on the curve shrinks to their
 *    distance, but not below the minimum size.
 *  - Approximation (CGAL's approx_is_too_large): two neighbours whose
 *    chord midpoint lies further than chordDeviationTolerance from the curve
 *    at their mid-arc are shrunk to at most their distance / 2.1 and
 *    repopulated, like an intersecting pair. The size function cannot bound
 *    this: it is angle-based, and neighbours sit 1.8 radii apart. Chords
 *    from a corner where two curves are G1-tangent are not checked.
 *  - Minimum size (CGAL's minimal_size, OPE-249): no ball is placed smaller
 *    than minimumRadius, which the caller resolves from
 *    SurfaceMesh3DQualitySettings::minimumFeatureWidth or, by default, from
 *    defaultMinimumSize(), and a ball repair would shrink below it gets
 *    exactly that size and is not shrunk by a non-neighbour or
 *    the chord check again, so curves touching away from a corner cannot
 *    shrink each other without bound. Balls at the minimum size may overlap
 *    non-neighbours. No ball's radius is below the minimum size, also after
 *    repair, so no ball at that size hides another (OPE-300).
 *
 * The size function is the spacing of the existing boundary discretization
 * along each curve, at most maximumRadius. Only the enlarged ball of a
 * G1-tangent corner may be wider: small balls there shrink each other in the
 * narrow gap between the curves (OPE-218). No ball is wider than half the
 * distance from its centre to the nearest surface sharing no corner with it
 * (NonIncidentSurfaceDistance), so a curve lying close to a surface it has
 * nothing to do with is protected by balls that stay clear of that surface.
 *
 * chordDeviationTolerance is the surface's (SurfaceMesh3DQualitySettings), so
 * curve segments and facets meet one bound; an infinite tolerance flags
 * nothing.
 *
 * Rewrites discretization in place, replacing every protected curve's
 * interior points (corners are kept), and returns the
 * balls by index (ProtectingBalls): their weights, and which of them the
 * surface cap floored. Seam twins get their original edge's points in
 * reverse; degenerate edges are left as they are.
 */
class ProtectingBallPlacer
{
public:
    /// CGAL Mesh_3's: repair shrinks two intersecting balls to at most their
    /// distance divided by this, so two curves closer than DISTANCE_DIVISOR
    /// times the minimum size cannot be separated.
    static constexpr double DISTANCE_DIVISOR = 2.1;

    /// The minimum size when the caller names none: 1e-3 of the model's
    /// bounding-box diagonal (GeometryCollection3D::getBoundingBox()).
    static double defaultMinimumSize(const Eigen::AlignedBox3d& boundingBox);

    static ProtectingBalls place(DiscretizationResult3D& discretization,
                                 const Topology3D::Topology3D& topology,
                                 const Geometry3D::GeometryCollection3D& geometry,
                                 const ProtectingBallBounds& bounds);
};

} // namespace Meshing
