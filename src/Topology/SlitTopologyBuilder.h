#pragma once

#include "Topology/Topology3D.h"

#include <array>
#include <string>
#include <vector>

namespace Topology3D
{

/// Two edges that follow the same curve in space.
struct CoincidentEdges
{
    std::array<std::string, 2> edgeIds;
    /// The start corner of one lies at the end corner of the other.
    bool isReversed;
};

/// Two identical surfaces lying on each other and facing opposite ways: a cut
/// of zero thickness into a solid.
struct Slit
{
    std::array<std::string, 2> surfaceIds;
    /// The boundary edges of the two surfaces, paired up. An edge the two
    /// share is left out.
    std::vector<CoincidentEdges> coincidentEdges;
};

/**
 * @brief Builds a topology in which the given slits are closed: their two
 * surfaces are gone, and what lay on either side is joined.
 *
 * Coincident edges become one edge, and so do the corners at their ends. The
 * smallest id of the joined ones stands for all of them, and with it that
 * entity's geometry. A joined edge is adjacent to every surface its members
 * were adjacent to, except the dropped ones, and lists a surface twice when it
 * lies on both sides. An edge left with no surface is dropped, and so is a
 * corner left with no edge.
 *
 * Composites and the seam pairs of the remaining edges are kept; a joined edge
 * that lies inside a composite is dropped. The CAD geometry is untouched.
 * Volumes are not carried over, since Topology3D never reads them.
 *
 * No surface of a slit may be in a composite or in another slit, and no seam
 * twin may be among the coincident edges.
 */
class SlitTopologyBuilder
{
public:
    static Topology3D build(const Topology3D& topology, const std::vector<Slit>& slits);
};

} // namespace Topology3D
