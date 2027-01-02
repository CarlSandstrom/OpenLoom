#pragma once

#include "Meshing/Data/3D/BoundaryDefectReport3D.h"
#include "Topology/CompositeTopologyBuilder.h"

#include <string>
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

struct NarrowSurfaceGrouping
{
    /// Every composite of the merged topology: the groups the merge built,
    /// and the caller composites it left alone. CompositeTopologyBuilder
    /// takes them as they are.
    std::vector<Topology3D::CompositeSurface> composites;

    /// The ids of the composites the merge created or extended, in the order
    /// they appear in composites.
    std::vector<std::string> automaticCompositeIds;

    /// The narrow surfaces that joined nothing.
    std::vector<NarrowSurface3D> unmergedNarrowSurfaces;
};

/**
 * @brief Merges each narrow surface with the neighbours it continues flat, or
 * one of negligible width with its flattest neighbour, as composite surfaces.
 *
 * A label is the id a surface carries in the mesh: its caller composite's, or
 * its own when it belongs to none. NarrowSurfaceFinder reports labels, and
 * the grouper joins labels. A neighbour of a narrow label is a label across
 * one of its boundary curves (seam twins skipped). It is flat when, on every
 * curve the two share, EdgeWedgeAngle measures them within
 * FLATNESS_TOLERANCE_DEGREES of 180, probing a quarter of the narrow label's
 * width into each.
 *
 * A narrow label joins all its flat plain-surface neighbours and the flattest
 * of its flat caller composites (ties by id).
 *
 * A strip is a narrow label with no flat neighbour and a width of at most
 * NEGLIGIBLE_WIDTH_FRACTION of the minimum feature width. It joins the single
 * neighbour it meets at the largest angle (ties by id), and the mesh may then
 * cut across it. Joining both sides would drop the real crease between them.
 * Neighbours whose angle cannot be measured are passed over. The neighbour must
 *  - not be a strip itself: strips would chain, as on a fine staircase, into a
 *    composite wider than the width limit;
 *  - share curves of at least MINIMUM_SHARED_LENGTH_PER_WIDTH widths in all,
 *    which leaves out those at the label's short ends. Curves that a third
 *    label shares do not count, since a composite keeps them;
 *  - meet it at MINIMUM_MERGE_ANGLE_DEGREES or more. That lets right-angle
 *    steps through with a margin and leaves sharp folds alone;
 *  - share curves along which the label is negligibly narrow all the way, not
 *    only where its width was measured: every point sampled on them lies
 *    within the width limit of the label's boundary curves not shared with
 *    the neighbour. Curves inside the label, such as seams, do not count. A
 *    wide face with a hole close to its edge fails this;
 *  - bring no other edge longer than the width limit inside the group the
 *    join makes. Two wide faces that join the same wall of a thin cut would
 *    otherwise lose the real edge between them.
 *
 * The joins between flat neighbours come first, then the others, each in
 * narrow-id order. One that would put two caller composites in one group is
 * skipped, with a warning. A group keeps its caller composite's id, or else is
 * named auto_<its smallest narrow id>. A narrow label of width 0 joins nothing.
 */
class NarrowSurfaceGrouper
{
public:
    static constexpr double FLATNESS_TOLERANCE_DEGREES = 10.0;
    static constexpr double NEGLIGIBLE_WIDTH_FRACTION = 1.0 / 20.0;
    static constexpr double MINIMUM_SHARED_LENGTH_PER_WIDTH = 10.0;
    static constexpr double MINIMUM_MERGE_ANGLE_DEGREES = 80.0;

    static NarrowSurfaceGrouping group(const Geometry3D::GeometryCollection3D& geometry,
                                       const Topology3D::Topology3D& topology,
                                       const std::vector<NarrowSurface3D>& narrowSurfaces,
                                       double minimumFeatureWidth);
};

} // namespace Meshing
