#pragma once

#include "Common/Types.h"

#include <array>
#include <utility>
#include <vector>

namespace Meshing
{

/**
 * @brief Lists the tetrahedra whose smallest dihedral angle is below a bound.
 */
class SliverFinder
{
public:
    /// (smallest dihedral angle in degrees, index into tetrahedra) of every
    /// tetrahedron below sliverAngleDegrees, worst first, ties in index order.
    /// tetrahedra index into nodes.
    static std::vector<std::pair<double, std::size_t>> find(const std::vector<std::array<NodeId, 4>>& tetrahedra,
                                                            const std::vector<Point3D>& nodes,
                                                            double sliverAngleDegrees);
};

} // namespace Meshing
