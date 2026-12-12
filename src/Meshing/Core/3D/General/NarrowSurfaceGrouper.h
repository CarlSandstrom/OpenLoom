#pragma once

#include "Meshing/Data/3D/BoundaryDefectReport3D.h"
#include "Topology/CompositeTopologyBuilder.h"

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

    /// The composites the merge created or extended.
    std::vector<Topology3D::CompositeSurface> automaticComposites;

    /// The narrow surfaces that joined nothing.
    std::vector<NarrowSurface3D> unmergedNarrowSurfaces;
};

/**
 * @brief Merges each narrow surface with the neighbours it continues flat, as
 * composite surfaces.
 *
 * A unit is a surface or a caller composite: the ids NarrowSurfaceFinder
 * reports. A neighbour of a narrow unit is a unit across one of its boundary
 * curves (seam twins skipped). It is flat when, on every curve the two share,
 * EdgeWedgeAngle measures them within 10 degrees of 180, stepping a quarter of
 * the narrow unit's width into each.
 *
 * A narrow unit joins all its flat plain-surface neighbours and the flattest
 * of its flat caller composites (ties by id). Joins are made in narrow-id
 * order; one that would put two caller composites in one group is skipped,
 * with a warning. A group keeps its caller composite's id, or else is named
 * auto_<its smallest narrow id>.
 */
class NarrowSurfaceGrouper
{
public:
    static NarrowSurfaceGrouping group(const Geometry3D::GeometryCollection3D& geometry,
                                       const Topology3D::Topology3D& topology,
                                       const std::vector<NarrowSurface3D>& narrowSurfaces);
};

} // namespace Meshing
