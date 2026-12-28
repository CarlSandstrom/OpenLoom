#include "Meshing/Core/3D/General/WeightIncreaseRegion.h"

#include "Meshing/Connectivity/FaceKey.h"
#include "Meshing/Core/3D/General/RegularConflictRegion.h"
#include "Meshing/Data/3D/MeshData3D.h"
#include "Meshing/Data/3D/TetrahedronElement.h"
#include "Meshing/Data/Base/MeshConnectivity.h"

#include <utility>

namespace Meshing
{

WeightIncreaseRegion::WeightIncreaseRegion(NodeId vertex,
                                           const MeshData3D& meshData,
                                           const MeshConnectivity& connectivity) :
    meshData_(&meshData),
    connectivity_(&connectivity),
    point_(meshData.getNode(vertex)->getCoordinates()),
    elements_(connectivity.getNodeElements(vertex)),
    visited_(elements_.begin(), elements_.end())
{
}

bool WeightIncreaseRegion::grow(double weight)
{
    auto previousSize = elements_.size();
    for (auto elementId : std::exchange(rejectedNeighbours_, {}))
        addToRegionOrRejected(elementId, weight);

    for (; expandedCount_ < elements_.size(); ++expandedCount_)
    {
        auto& tetrahedron = dynamic_cast<const TetrahedronElement&>(*meshData_->getElement(elements_[expandedCount_]));
        for (auto& faceNodes : tetrahedron.getFaces())
        {
            auto& [first, second] = connectivity_->getFaceElements(FaceKey(faceNodes));
            for (auto neighbour : {first, second})
                if (neighbour != ElementId::INVALID && visited_.insert(neighbour).second)
                    addToRegionOrRejected(neighbour, weight);
        }
    }
    return elements_.size() > previousSize;
}

void WeightIncreaseRegion::addToRegionOrRejected(ElementId elementId, double weight)
{
    auto& tetrahedron = dynamic_cast<const TetrahedronElement&>(*meshData_->getElement(elementId));
    auto conflicting = RegularConflictRegion::conflicts(tetrahedron, point_, weight, *meshData_);
    auto& destination = conflicting ? elements_ : rejectedNeighbours_;
    destination.push_back(elementId);
}

} // namespace Meshing
