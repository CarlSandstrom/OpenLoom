#pragma once

#include "Topology/Topology3D.h"
#include <string>
#include <vector>

namespace Topology3D
{

/// A caller-named group of CAD surfaces that the mesh treats as one surface.
struct CompositeSurface
{
    std::string id;
    std::vector<std::string> surfaceIds;
};

/**
 * @brief Builds a topology in which each composite surface has no edge or
 * corner inside it.
 *
 * An edge is internal when it has adjacent surfaces and all of them belong to
 * one composite. That includes the members' seam edges and their twins.
 * Internal edges are dropped, together with any seam pair that involves one,
 * and so is every corner whose connected edges are all dropped. Surfaces keep
 * their ids, with their edge, corner and loop lists filtered.
 *
 * The CAD geometry is untouched: members stay separate surfaces for
 * restriction, projection and smoothing. Volumes are not carried over, since
 * Topology3D never reads them.
 *
 * The topology may already have composites. The given groups replace them,
 * and each existing composite must lie whole inside one group; its members
 * count as connected, since the edges between them are already gone.
 *
 * Throws TopologyException on an unknown surface, a surface in two groups, a
 * group with fewer than two members, members not connected through internal
 * edges, a composite id that is already a surface id or another composite's
 * id, and an existing composite split across groups or left out of them.
 */
class CompositeTopologyBuilder
{
public:
    static Topology3D build(const Topology3D& topology, const std::vector<CompositeSurface>& composites);
};

} // namespace Topology3D
