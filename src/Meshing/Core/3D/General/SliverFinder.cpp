#include "Meshing/Core/3D/General/SliverFinder.h"

#include "Meshing/Core/3D/General/ElementGeometry3D.h"

#include <algorithm>

namespace Meshing
{

std::vector<std::pair<double, std::size_t>> SliverFinder::find(const std::vector<std::array<NodeId, 4>>& tetrahedra,
                                                               const std::vector<Point3D>& nodes,
                                                               double sliverAngleDegrees)
{
    std::vector<std::pair<double, std::size_t>> slivers;
    for (std::size_t index = 0; index < tetrahedra.size(); ++index)
    {
        auto angle = ElementGeometry3D::computeMinimumDihedralAngle(tetrahedra[index], nodes);
        if (angle < sliverAngleDegrees) slivers.emplace_back(angle, index);
    }
    std::sort(slivers.begin(), slivers.end());
    return slivers;
}

} // namespace Meshing
