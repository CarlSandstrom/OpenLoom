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
 * One with no flat neighbour, at most NEGLIGIBLE_WIDTH_FRACTION of the minimum
 * feature width wide, joins the single neighbour it meets at the largest angle
 * (ties by id). The mesh may then cut across it, which moves the boundary by
 * about its width at most. It joins one neighbour only, because joining both
 * sides would drop the real crease between them. To qualify, the curves the two
 * share, and no third surface does, must be at least
 * MINIMUM_SHARED_LENGTH_PER_WIDTH widths long in all, which leaves out the
 * neighbours at its short ends, and the angle at least SHARP_FOLD_DEGREES,
 * below which the merge would hide a sharp fold.
 *
 * Joins are made in narrow-id order; one that would put two caller composites
 * in one group is skipped, with a warning. A group keeps its caller composite's
 * id, or else is named auto_<its smallest narrow id>. A narrow label of width 0
 * joins nothing.
 */
class NarrowSurfaceGrouper
{
public:
    static constexpr double FLATNESS_TOLERANCE_DEGREES = 10.0;
    static constexpr double NEGLIGIBLE_WIDTH_FRACTION = 1.0 / 20.0;
    static constexpr double MINIMUM_SHARED_LENGTH_PER_WIDTH = 10.0;
    static constexpr double SHARP_FOLD_DEGREES = 80.0;

    static NarrowSurfaceGrouping group(const Geometry3D::GeometryCollection3D& geometry,
                                       const Topology3D::Topology3D& topology,
                                       const std::vector<NarrowSurface3D>& narrowSurfaces,
                                       double minimumFeatureWidth);
};

} // namespace Meshing
