#pragma once

#include "Common/Types.h"

#include <array>
#include <cstddef>
#include <vector>

namespace Meshing
{
class MeshConnectivity;
class MeshData3D;
class TetrahedronElement;
} // namespace Meshing

namespace Meshing
{

/**
 * @brief The conflict region of a point in the weighted (regular)
 * tetrahedralization, and CGAL's test for whether the point may be inserted
 * at all. Shared by the facet and tetrahedron levels of the CGAL-style
 * refinement (SurfaceDelaunayRefiner, TetrahedronDelaunayRefiner).
 */
namespace RegularConflictRegion
{

/// Whether point, carrying weight, lies inside or on tetrahedron's
/// orthosphere. False for a flat tetrahedron, which has none.
bool conflicts(const TetrahedronElement& tetrahedron, const Point3D& point, double weight, const MeshData3D& meshData);

/// The tetrahedra in conflict with point, grown from seeds across shared
/// faces. In a regular triangulation that region is connected, so this finds
/// the same set as scanning every tetrahedron, at the cost of the region
/// alone. Empty when no seed conflicts. A seed of ElementId::INVALID is ignored.
std::vector<ElementId> find(const std::array<ElementId, 2>& seeds,
                              const Point3D& point,
                              const MeshData3D& meshData,
                              const MeshConnectivity& connectivity);

/// Whether point would be hidden by, or coincide with, a vertex of the
/// tetrahedra it conflicts with: power distance |point - v|^2 - w_v <= 0. A
/// hidden point is not a vertex of the regular triangulation, so inserting it
/// breaks the triangulation; a coincident one duplicates a node. CGAL's
/// insert refuses both.
/// The tetrahedra that vertex's weight rising to newWeight destroys: every
/// tetrahedron incident to vertex (raising its weight puts the vertex inside
/// their orthospheres, flat ones included, which the orthosphere test cannot
/// decide), grown across shared faces into every tetrahedron whose
/// orthosphere the reweighted vertex lies inside. newWeight must exceed the
/// vertex's current weight.
std::vector<ElementId> findForWeightIncrease(NodeId vertex,
                                             double newWeight,
                                             const MeshData3D& meshData,
                                             const MeshConnectivity& connectivity);

bool isHiddenOrDuplicate(const Point3D& point, const std::vector<ElementId>& region, const MeshData3D& meshData);

} // namespace RegularConflictRegion

} // namespace Meshing
