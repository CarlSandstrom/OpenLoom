#pragma once

#include "Common/Types.h"
#include "Meshing/Data/3D/MeshData3D.h"
#include "Meshing/Data/3D/TetrahedronElement.h"
#include <array>
#include <optional>
#include <vector>

namespace Meshing
{

class MeshConnectivity;

/**
 * @brief Query operations for 3D meshes (read-only)
 *
 * Provides methods for querying mesh data without modifying it.
 * Handles algorithms like finding conflicting tetrahedra, cavity boundaries,
 * and face adjacency lookups.
 */
class MeshQueries3D
{
public:
    /**
     * @brief Construct mesh queries with mesh data
     * @param meshData Reference to the 3D mesh data (read-only)
     * @param connectivity Adjacency of the same mesh, the one its mutator keeps current
     */
    MeshQueries3D(const MeshData3D& meshData, const MeshConnectivity& connectivity);

    /**
     * @brief Find the conflict region of a (possibly weighted) point: the
     * tetrahedra whose orthogonal sphere contains it, connected through shared
     * faces to one that contains the point. Empty for a point outside every
     * tetrahedron, or hidden by a heavier vertex.
     *
     * Exact ties count as conflicts, so a tie far from the point could
     * otherwise join the cavity as a separate piece (OPE-251).
     *
     * Assumes a triangulation without gaps or flat tetrahedra. In a mesh whose
     * tetrahedra touch only in an edge or a vertex, a point lying there can get
     * a part of its region. Searches near the point; only when that finds no
     * tetrahedron containing it, as for a point outside the mesh, does it test
     * them all.
     *
     * @param point The point to test
     * @param pointWeight The point's own weight (0 for an unweighted query)
     * @param searchStart A node near the point, to start looking from. Affects
     * the time taken and the order of the result, not which tetrahedra it holds
     * @return IDs of conflicting tetrahedra
     */
    std::vector<ElementId> findConflictingTetrahedra(const Point3D& point,
                                                     double pointWeight = 0.0,
                                                     NodeId searchStart = NodeId::INVALID) const;

    /**
     * @brief Find the boundary of the cavity formed by conflicting tetrahedra
     * @param conflictingIndices Indices of conflicting tetrahedra
     * @return Boundary triangular faces of the cavity (as node ID triplets)
     */
    std::vector<std::array<NodeId, 3>> findCavityBoundary(const std::vector<ElementId>& conflictingIndices) const;

    /**
     * @brief Find all tetrahedra containing a specific face
     *
     * Returns the IDs of all tetrahedra that have all three specified nodes
     * as vertices (at most 2 tetrahedra share a face).
     *
     * @param nodeId1 First node ID of the face
     * @param nodeId2 Second node ID of the face
     * @param nodeId3 Third node ID of the face
     * @return Vector of tetrahedron IDs containing the face
     */
    std::vector<ElementId> findTetrahedraWithFace(NodeId nodeId1, NodeId nodeId2, NodeId nodeId3) const;

    /**
     * @brief Find the opposite vertex of a face in a tetrahedron
     *
     * Given a tetrahedron and three nodes forming a face, returns the
     * fourth node (the apex opposite to that face).
     *
     * @param tetId The tetrahedron ID
     * @param faceNode1 First node of the face
     * @param faceNode2 Second node of the face
     * @param faceNode3 Third node of the face
     * @return Node ID of the opposite vertex, or std::nullopt if not found
     */
    std::optional<NodeId> findOppositeVertex(ElementId tetId, NodeId faceNode1, NodeId faceNode2, NodeId faceNode3) const;

private:
    const MeshData3D& meshData_;
    const MeshConnectivity& connectivity_;
};

} // namespace Meshing
