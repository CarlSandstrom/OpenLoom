#pragma once

#include "Meshing/Data/3D/BoundaryDefectReport3D.h"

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

/**
 * @brief Finds the surfaces narrower than a given width: those on which two
 * different boundary curves come closer than it.
 *
 * A surface's width is the smallest distance between two of its boundary
 * curves. A seam twin counts as its original curve, so a cylinder is not
 * measured across its own seam. The members of a composite surface are
 * measured as one surface, over the curves the composite keeps.
 *
 * Two curves meeting at a corner are 0 apart there, so a sample of one curve
 * within 6 widths of a corner it shares with the other is not measured
 * against that other curve. Along curves meeting at an angle a, the distance
 * at the edge of that zone is 6 sin(a) widths, so only corners sharper than
 * about 9.6 degrees make a surface narrow. Curves that share both ends, such
 * as a crescent's, are still measured between their tips.
 *
 * Two curves joined through short curves -- a small chamfer between them --
 * are as close at their ends as the chamfer is long, without the surface
 * being narrow. So the corners of a surface joined along its boundary by
 * curves no longer than 6 widths in all count as shared. A strip whose long
 * sides are joined by short ends is still measured away from those ends.
 *
 * Each curve is sampled by arc length at half the width, and each sample is
 * measured against the other curves' sample polylines, so the result does not
 * depend on where the other curve's samples fall. The polylines are binned in
 * a uniform grid one width across, and only segments in the sample's own and
 * neighbouring cells are measured.
 */
class NarrowSurfaceFinder
{
public:
    /// The surfaces narrower than widthThreshold, by surface (or composite)
    /// id. Throws MeshException unless widthThreshold is finite and strictly
    /// positive.
    static std::vector<NarrowSurface3D> find(const Geometry3D::GeometryCollection3D& geometry,
                                             const Topology3D::Topology3D& topology,
                                             double widthThreshold);
};

} // namespace Meshing
