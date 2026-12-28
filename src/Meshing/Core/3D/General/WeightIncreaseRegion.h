#pragma once

#include "Common/Types.h"

#include <cstddef>
#include <unordered_set>
#include <vector>

namespace Meshing
{
class MeshConnectivity;
class MeshData3D;
} // namespace Meshing

namespace Meshing
{

/**
 * @brief The tetrahedra that raising a vertex's weight destroys, grown step by
 * step as the weight rises.
 *
 * A higher weight only makes more tetrahedra conflict, and the predicate's sign
 * is exact, so the region never shrinks and each step tests only the neighbours
 * the step before rejected and the tetrahedra beyond those that now conflict.
 *
 * Valid only while the mesh does not change.
 */
class WeightIncreaseRegion
{
public:
    /// Starts as every tetrahedron incident to vertex: any increase puts the
    /// vertex inside their orthospheres, flat ones included, which the
    /// orthosphere test cannot decide.
    WeightIncreaseRegion(NodeId vertex, const MeshData3D& meshData, const MeshConnectivity& connectivity);

    /// Adds every tetrahedron reached across shared faces that conflicts with
    /// the vertex at weight, and returns whether any was added. weight must
    /// exceed the vertex's current weight and not decrease between calls.
    bool grow(double weight);

    /// The region, breadth first from the vertex's star.
    const std::vector<ElementId>& getElements() const { return elements_; }

    /// The tetrahedra across the region's faces that do not conflict at the
    /// last weight grown to.
    const std::vector<ElementId>& getRejectedNeighbours() const { return rejectedNeighbours_; }

private:
    const MeshData3D* meshData_;
    const MeshConnectivity* connectivity_;
    Point3D point_;
    std::vector<ElementId> elements_;
    std::vector<ElementId> rejectedNeighbours_;
    std::unordered_set<ElementId> visited_;
    /// How many of elements_, from the front, have had their neighbours visited.
    std::size_t expandedCount_ = 0;

    void addToRegionOrRejected(ElementId elementId, double weight);
};

} // namespace Meshing
