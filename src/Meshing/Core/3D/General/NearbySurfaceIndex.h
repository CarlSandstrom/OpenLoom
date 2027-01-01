#pragma once

#include "Common/Types.h"
#include "Meshing/Core/3D/General/BoundingBoxTree.h"

#include <array>
#include <cstddef>
#include <set>
#include <vector>

namespace Geometry3D
{
class ISurface3D;
} // namespace Geometry3D

namespace Meshing
{

/**
 * @brief Tells which of a set of surfaces a point may lie on, without
 * projecting it: a projection onto a spline is slow.
 *
 * Each surface is covered, over its whole parameter range, with cells of two
 * flat triangles. A cell's reach is how far from their planes the surface may
 * be. A point is near a surface when it lies in a cell's box, widened by the
 * reach, and within the reach of one of the two planes. The answer errs on the
 * side of too many surfaces: a caller still has to project onto those it gets.
 */
class NearbySurfaceIndex
{
public:
    /// A point within tolerance of a surface counts as on it.
    NearbySurfaceIndex(const std::vector<const Geometry3D::ISurface3D*>& surfaces, double tolerance);

    /// The surfaces point may lie on, by their index in the vector given to
    /// the constructor.
    std::set<std::size_t> findNear(const Point3D& point) const;

private:
    struct Cell
    {
        std::size_t surfaceIndex;
        std::array<Eigen::Hyperplane<double, 3>, 2> trianglePlanes;
        double reach; // how far from the planes the surface may be
    };

    std::vector<Cell> cells_;
    BoundingBoxTree tree_; // over cells_, each box widened by the cell's reach
};

} // namespace Meshing
