#include "Meshing/Core/3D/General/TetrahedronQualityGuard.h"

#include "Meshing/Core/3D/General/ElementGeometry3D.h"

namespace Meshing
{

namespace
{

// Six times the signed volume; only its sign is used.
double orientation(const std::array<NodeId, 4>& tetrahedron, const std::vector<Point3D>& nodes)
{
    auto& first = nodes[tetrahedron[0].value()];
    return (nodes[tetrahedron[1].value()] - first)
        .cross(nodes[tetrahedron[2].value()] - first)
        .dot(nodes[tetrahedron[3].value()] - first);
}

bool inverts(const std::array<NodeId, 4>& tetrahedron,
             const std::vector<Point3D>& current,
             const std::vector<Point3D>& proposed)
{
    auto before = orientation(tetrahedron, current);
    auto after = orientation(tetrahedron, proposed);
    return (before > 0.0 && after <= 0.0) || (before < 0.0 && after >= 0.0);
}

bool worsensSliver(const std::array<NodeId, 4>& tetrahedron,
                   const std::vector<Point3D>& current,
                   const std::vector<Point3D>& proposed,
                   double sliverAngleDegrees)
{
    if (!(sliverAngleDegrees > 0.0)) return false;
    auto after = ElementGeometry3D::computeMinimumDihedralAngle(tetrahedron, proposed);
    return after < sliverAngleDegrees && after < ElementGeometry3D::computeMinimumDihedralAngle(tetrahedron, current);
}

} // namespace

TetrahedronQualityGuard::TetrahedronQualityGuard(const std::vector<std::array<NodeId, 4>>& tetrahedra,
                                                 double sliverAngleDegrees) :
    tetrahedra_(tetrahedra),
    sliverAngleDegrees_(sliverAngleDegrees)
{
    for (size_t tetrahedronIndex = 0; tetrahedronIndex < tetrahedra_.size(); ++tetrahedronIndex)
        for (auto nodeId : tetrahedra_[tetrahedronIndex])
            tetrahedraByNode_[nodeId].push_back(tetrahedronIndex);
}

bool TetrahedronQualityGuard::revertInvertingOrSliveringMoves(const std::vector<Point3D>& current,
                                                              std::vector<Point3D>& proposed) const
{
    std::vector<NodeId> movedNodeIds;
    for (auto& [nodeId, tetrahedronIndices] : tetrahedraByNode_)
    {
        if (proposed[nodeId.value()] != current[nodeId.value()])
            movedNodeIds.push_back(nodeId);
    }

    bool anyReverted = false;
    bool reverted = true;
    while (reverted)
    {
        reverted = false;
        for (auto nodeId : movedNodeIds)
        {
            if (proposed[nodeId.value()] == current[nodeId.value()])
                continue;

            for (auto tetrahedronIndex : tetrahedraByNode_.at(nodeId))
            {
                auto& tetrahedron = tetrahedra_[tetrahedronIndex];
                if (!inverts(tetrahedron, current, proposed) &&
                    !worsensSliver(tetrahedron, current, proposed, sliverAngleDegrees_))
                    continue;

                for (auto cornerNodeId : tetrahedron)
                    proposed[cornerNodeId.value()] = current[cornerNodeId.value()];
                reverted = true;
                anyReverted = true;
                break;
            }
        }
    }
    return anyReverted;
}

} // namespace Meshing
