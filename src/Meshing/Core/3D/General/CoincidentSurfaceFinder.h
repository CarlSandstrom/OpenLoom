#pragma once

#include "Topology/SlitTopologyBuilder.h"

#include <array>
#include <string>
#include <vector>

namespace Geometry3D
{
class GeometryCollection3D;
} // namespace Geometry3D

namespace Meshing
{

/// The surfaces that lie on each other, each pair in one of the two lists. Ids
/// within a pair, and the pairs of a list, are sorted.
struct CoincidentSurfaces
{
    std::vector<Topology3D::Slit> slits;
    std::vector<std::array<std::string, 2>> otherPairs;
};

/**
 * @brief Finds the CAD surfaces that lie on each other, in part or whole.
 *
 * A mesh point there is on both surfaces, so refinement cannot tell which one
 * a facet belongs to and never ends.
 *
 * Each surface is sampled inside its trimmed boundary. A sample lies on
 * another surface when it is within 1e-6 of the model's bounding-box diagonal
 * of it, inside its trimmed boundary, and the two normals are parallel. One
 * such sample makes the two surfaces coincident, unless they share a boundary
 * edge: neighbours that meet almost smoothly come within the tolerance next to
 * it, so at least half of the samples of one of them must lie on the other.
 * An overlap smaller than that is missed. So may be one smaller than the sample
 * spacing, or on a surface too thin for the finest grid of samples. Members of
 * one composite are not compared: they count as one surface.
 *
 * Two coincident surfaces are a slit when
 *  - every sample of each lies on the other, with opposite normals;
 *  - their boundary edges match one to one, as the same edge or as two edges
 *    along the same curve. Seam twins and degenerate edges match nothing;
 *  - at least one edge is the same and bounds nothing else: the closed end of
 *    the slit, around which one solid continues. Two equal solids stacked on
 *    each other have none, also when they share edges or the surface itself,
 *    and must not be joined;
 *  - neither is in a composite or in another slit.
 */
class CoincidentSurfaceFinder
{
public:
    static CoincidentSurfaces find(const Geometry3D::GeometryCollection3D& geometry,
                                   const Topology3D::Topology3D& topology);
};

} // namespace Meshing
