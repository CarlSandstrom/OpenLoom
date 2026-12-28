#include "Meshing/Core/3D/General/MeshOperations3D.h"
#include "Common/Exceptions/GeometryException.h"
#include "Common/Exceptions/MeshException.h"
#include "Meshing/Connectivity/EdgeKey.h"
#include "Meshing/Core/3D/General/RobustPredicates3D.h"
#include "Meshing/Data/3D/MeshData3D.h"
#include "Meshing/Data/3D/MeshMutator3D.h"
#include "Meshing/Data/3D/Node3D.h"
#include "Meshing/Data/3D/TetrahedronElement.h"
#include "spdlog/spdlog.h"
#include <algorithm>
#include <limits>
#include <set>
#include <unordered_set>

namespace Meshing
{

namespace
{

// A coplanar cavity boundary face that growCavityThroughCoplanarFaces()
// declined to grow through (see its comment): the two tetrahedra that used
// to share it -- one on the conflicting (removed) side, one on the kept
// (neighbor) side -- need a local 3-way split around the new vertex instead
// of a plain fan. Captured before either tetrahedron is removed, since
// findOppositeVertex() needs both to still exist.
struct CoplanarFaceSplit
{
    std::array<NodeId, 3> face;
    NodeId apex0;
    ElementId neighborTetrahedronId;
    NodeId apex1;
};

// The cavity boundary faces a plain vertex fan covers, and the coplanar
// faces that need a split instead.
struct CavityBoundaryPartition
{
    std::vector<std::array<NodeId, 3>> normalFaces;
    std::vector<CoplanarFaceSplit> splits;
};

CavityBoundaryPartition partitionCavityBoundary(const Point3D& point,
                                                const std::vector<ElementId>& conflicting,
                                                const MeshData3D& meshData,
                                                const MeshQueries3D& queries);
const Point3D& nodeCoordinates(const MeshData3D& meshData, NodeId nodeId);
bool isCoplanarWithFace(const Point3D& vertex, const std::array<NodeId, 3>& face, const MeshData3D& meshData);
int eulerCharacteristic(const std::vector<std::array<NodeId, 3>>& boundary);

} // namespace

MeshOperations3D::MeshOperations3D(MeshData3D& meshData, MeshMutator3D& mutator, const MeshConnectivity& connectivity) :
    meshData_(meshData),
    queries_(meshData, connectivity),
    mutator_(mutator)
{
}

std::array<NodeId, 4> MeshOperations3D::createBoundingTetrahedron(const std::vector<Point3D>& points)
{
    if (points.empty())
    {
        OPENLOOM_THROW_CODE(OpenLoom::MeshException,
                            OpenLoom::MeshException::ErrorCode::INVALID_OPERATION,
                            "createBoundingTetrahedron called with empty point list");
    }

    double minX = std::numeric_limits<double>::max();
    double minY = std::numeric_limits<double>::max();
    double minZ = std::numeric_limits<double>::max();
    double maxX = std::numeric_limits<double>::lowest();
    double maxY = std::numeric_limits<double>::lowest();
    double maxZ = std::numeric_limits<double>::lowest();

    for (const auto& point : points)
    {
        minX = std::min(minX, point.x());
        minY = std::min(minY, point.y());
        minZ = std::min(minZ, point.z());
        maxX = std::max(maxX, point.x());
        maxY = std::max(maxY, point.y());
        maxZ = std::max(maxZ, point.z());
    }

    double extentX = maxX - minX;
    double extentY = maxY - minY;
    double extentZ = maxZ - minZ;
    // At least 1.0 so a degenerate (flat or single-point) set still gets a usable margin
    double maxDimension = std::max({extentX, extentY, extentZ, 1.0});
    double margin = maxDimension * 10.0;

    // One corner below the box's minimum corner, three reaching far out along each axis
    Point3D corner0(minX - margin, minY - margin, minZ - margin);
    Point3D corner1(maxX + 3.0 * margin, minY - margin, minZ - margin);
    Point3D corner2(minX - margin, maxY + 3.0 * margin, minZ - margin);
    Point3D corner3(minX - margin, minY - margin, maxZ + 3.0 * margin);

    std::array<NodeId, 4> nodeIds = {mutator_.addNode(corner0),
                                     mutator_.addNode(corner1),
                                     mutator_.addNode(corner2),
                                     mutator_.addNode(corner3)};

    mutator_.addElement(std::make_unique<TetrahedronElement>(nodeIds));
    mutator_.setBoundingNodeIds(nodeIds);

    spdlog::debug("MeshOperations3D::createBoundingTetrahedron: Created with nodes ({}, {}, {}, {})",
                  nodeIds[0].value(), nodeIds[1].value(), nodeIds[2].value(), nodeIds[3].value());

    return nodeIds;
}

std::optional<NodeId> MeshOperations3D::insertVertexBowyerWatson(const Point3D& point,
                                                                 const std::vector<std::string>& geometryIds,
                                                                 double weight,
                                                                 NodeId searchStart)
{
    auto conflicting = queries_.findConflictingTetrahedra(point, weight, searchStart);
    if (conflicting.empty()) return std::nullopt;
    return insertVertexBowyerWatson(point, std::move(conflicting), geometryIds, weight);
}

NodeId MeshOperations3D::insertVertexBowyerWatson(const Point3D& point,
                                                  std::vector<ElementId> conflicting,
                                                  const std::vector<std::string>& geometryIds,
                                                  double weight)
{
    if (conflicting.empty())
    {
        OPENLOOM_THROW_CODE(OpenLoom::MeshException,
                            OpenLoom::MeshException::ErrorCode::INVALID_OPERATION,
                            "insertVertexBowyerWatson: empty conflict region for point (" + std::to_string(point.x()) +
                                ", " + std::to_string(point.y()) + ", " + std::to_string(point.z()) + ")");
    }

    conflicting = growCavityThroughCoplanarFaces(point, std::move(conflicting));
    auto partition = partitionCavityBoundary(point, conflicting, meshData_, queries_);

    // Remove conflicting tetrahedra, plus each split's neighbor tetrahedron
    // (captured by partitionCavityBoundary() before removal, since it isn't in `conflicting`).
    for (ElementId tetrahedronId : conflicting)
    {
        mutator_.removeElement(tetrahedronId);
    }
    for (const auto& split : partition.splits)
    {
        mutator_.removeElement(split.neighborTetrahedronId);
    }

    auto nodeId = geometryIds.empty() ? mutator_.addNode(point, weight) : mutator_.addBoundaryNode(point, geometryIds, weight);

    retriangulate(nodeId, partition.normalFaces);
    for (const auto& split : partition.splits)
    {
        splitCoplanarBoundaryFace(nodeId, split.face, split.apex0, split.apex1);
    }

    return nodeId;
}

std::vector<std::array<NodeId, 4>> MeshOperations3D::raiseVertexWeight(NodeId vertexNodeId,
                                                                       double newWeight,
                                                                       const std::vector<ElementId>& cavity)
{
    auto boundary = queries_.findCavityBoundary(cavity);
    std::vector<std::array<NodeId, 4>> removed;
    for (auto elementId : cavity)
    {
        auto& nodeIds = dynamic_cast<const TetrahedronElement*>(meshData_.getElement(elementId))->getNodeIds();
        removed.push_back({nodeIds[0], nodeIds[1], nodeIds[2], nodeIds[3]});
        mutator_.removeElement(elementId);
    }
    mutator_.setNodeWeight(vertexNodeId, newWeight);
    retriangulate(vertexNodeId, boundary);
    return removed;
}

std::vector<ElementId> MeshOperations3D::growCavityThroughCoplanarFaces(
    const Point3D& point, std::vector<ElementId> conflicting) const
{
    std::unordered_set<ElementId> conflictingSet(conflicting.begin(), conflicting.end());

    bool grew = true;
    while (grew)
    {
        grew = false;

        for (const auto& face : queries_.findCavityBoundary(conflicting))
        {
            if (!isCoplanarWithFace(point, face, meshData_))
                continue;

            auto touching = queries_.findTetrahedraWithFace(face[0], face[1], face[2]);
            auto neighbor = std::find_if(touching.begin(), touching.end(),
                                         [&conflictingSet](ElementId tetrahedronId)
                                         { return !conflictingSet.contains(tetrahedronId); });

            // Either there's no neighbor to extend into (a genuine domain
            // boundary) or both sides are already conflicting -- either way,
            // nothing more to do for this face here; insertVertexBowyerWatson()
            // handles whatever's left on the boundary afterward.
            if (neighbor == touching.end())
                continue;

            // Tentatively grow through this face and check whether the
            // result is still a topological sphere before committing
            // (OPE-173): growing indiscriminately can wrap the cavity into a
            // non-simply-connected shape (e.g. a solid-torus-shaped cavity
            // from wrapping all the way around an axis), which
            // retriangulate()'s single-point vertex fan cannot validly
            // cover. If committing would break that, leave this face
            // unresolved -- insertVertexBowyerWatson() falls back to a local
            // coplanar-face split for it instead.
            conflicting.push_back(*neighbor);
            if (eulerCharacteristic(queries_.findCavityBoundary(conflicting)) != 2)
            {
                conflicting.pop_back();
                continue;
            }

            conflictingSet.insert(*neighbor);
            grew = true;
        }
    }

    return conflicting;
}

void MeshOperations3D::addOrientedTetrahedron(const std::array<NodeId, 3>& face, NodeId apexNodeId)
{
    int orientation = RobustPredicates3D::orientationSign(nodeCoordinates(meshData_, face[0]),
                                                          nodeCoordinates(meshData_, face[1]),
                                                          nodeCoordinates(meshData_, face[2]),
                                                          nodeCoordinates(meshData_, apexNodeId));
    if (orientation == 0)
    {
        OPENLOOM_THROW_CODE(OpenLoom::MeshException,
                            OpenLoom::MeshException::ErrorCode::INVALID_OPERATION,
                            "addOrientedTetrahedron: apex " + std::to_string(apexNodeId.value()) +
                                " is coplanar with its face; the tetrahedron would have zero volume");
    }

    // orientationSign is negative when (point1 - point0) x (point2 - point0) points
    // towards the apex, which is the (face..., apex) order the mesh stores.
    auto nodeIds = orientation < 0 ? std::array<NodeId, 4>{face[0], face[1], face[2], apexNodeId} : std::array<NodeId, 4>{face[0], face[2], face[1], apexNodeId};

    mutator_.addElement(std::make_unique<TetrahedronElement>(nodeIds));
}

void MeshOperations3D::retriangulate(NodeId vertexNodeId,
                                     const std::vector<std::array<NodeId, 3>>& boundary)
{
    for (const auto& face : boundary)
    {
        addOrientedTetrahedron(face, vertexNodeId);
    }
}

void MeshOperations3D::splitCoplanarBoundaryFace(NodeId vertexNodeId,
                                                 const std::array<NodeId, 3>& face,
                                                 NodeId apex0,
                                                 NodeId apex1)
{
    // face and vertexNodeId are coplanar (that's why this face reached here
    // instead of retriangulate()): fanning a single tetrahedron onto face
    // from either apex would be zero-volume. Instead split face into 3
    // sub-triangles around vertexNodeId and fan each to BOTH apexes -- the
    // standard "pyramid subdivision" of the two tetrahedra (face, apex0) and
    // (face, apex1) that used to share this face, now sharing vertexNodeId
    // as an interior point of their common base instead.
    std::array<std::array<NodeId, 3>, 3> subFaces = {{
        {face[0], face[1], vertexNodeId},
        {face[1], face[2], vertexNodeId},
        {face[2], face[0], vertexNodeId},
    }};
    for (const auto& subFace : subFaces)
    {
        addOrientedTetrahedron(subFace, apex0);
        addOrientedTetrahedron(subFace, apex1);
    }
}

namespace
{

const Point3D& nodeCoordinates(const MeshData3D& meshData, NodeId nodeId)
{
    auto node = meshData.getNode(nodeId);
    if (!node) OPENLOOM_THROW_ENTITY_NOT_FOUND("Node", std::to_string(nodeId.value()));
    return node->getCoordinates();
}

// Whether vertex lies exactly in the plane through the face's three nodes -- i.e.
// whether the tetrahedron (vertex, face...) would have zero volume. Exact, not
// tolerance-based (see RobustPredicates3D).
bool isCoplanarWithFace(const Point3D& vertex, const std::array<NodeId, 3>& face, const MeshData3D& meshData)
{
    return RobustPredicates3D::orientationSign(nodeCoordinates(meshData, face[0]),
                                               nodeCoordinates(meshData, face[1]),
                                               nodeCoordinates(meshData, face[2]),
                                               vertex) == 0;
}

// Euler characteristic of the closed surface formed by a set of boundary
// triangles -- V - E + F. A topological sphere (the shape retriangulate()'s
// single-point vertex fan requires -- every boundary face must be "visible"
// via a straight line from the new vertex that stays inside the cavity) is
// always 2. growCavityThroughCoplanarFaces() uses this to detect when
// growing the cavity through one more coplanar face would produce something
// else -- e.g. a solid-torus-shaped cavity (Euler characteristic 0) from
// wrapping all the way around an axis, or a non-manifold boundary (an odd
// characteristic; see OPE-173) -- and declines that growth instead of
// producing a cavity the vertex fan can't validly cover.
int eulerCharacteristic(const std::vector<std::array<NodeId, 3>>& boundary)
{
    std::set<NodeId> vertices;
    std::set<EdgeKey> edges;
    for (const auto& face : boundary)
    {
        vertices.insert(face.begin(), face.end());
        for (size_t i = 0; i < 3; ++i)
            edges.insert(EdgeKey(face[i], face[(i + 1) % 3]));
    }
    return static_cast<int>(vertices.size()) - static_cast<int>(edges.size()) + static_cast<int>(boundary.size());
}

// Partitions the cavity boundary: growCavityThroughCoplanarFaces() only grows
// through a coplanar face when doing so keeps the cavity a topological
// sphere (OPE-173); any coplanar face it declined to grow through is
// still on the boundary here and needs a local 3-way split around the
// new vertex instead of retriangulate()'s single-point fan, which would
// otherwise create a zero-volume tetrahedron.
CavityBoundaryPartition partitionCavityBoundary(const Point3D& point,
                                                const std::vector<ElementId>& conflicting,
                                                const MeshData3D& meshData,
                                                const MeshQueries3D& queries)
{
    std::unordered_set<ElementId> conflictingSet(conflicting.begin(), conflicting.end());
    CavityBoundaryPartition partition;
    for (const auto& face : queries.findCavityBoundary(conflicting))
    {
        if (!isCoplanarWithFace(point, face, meshData))
        {
            partition.normalFaces.push_back(face);
            continue;
        }

        auto touching = queries.findTetrahedraWithFace(face[0], face[1], face[2]);
        auto conflictingSide = std::find_if(
            touching.begin(), touching.end(), [&](ElementId tetrahedronId)
            { return conflictingSet.contains(tetrahedronId); });
        auto neighbor = std::find_if(
            touching.begin(), touching.end(), [&](ElementId tetrahedronId)
            { return !conflictingSet.contains(tetrahedronId); });

        // Every point is inserted strictly inside the bounding tetrahedron, so a
        // cavity boundary face always has a tetrahedron on its far side. Without one,
        // the only cover would be a zero-volume tetrahedron.
        if (conflictingSide == touching.end() || neighbor == touching.end())
        {
            OPENLOOM_THROW_CODE(OpenLoom::MeshException,
                                OpenLoom::MeshException::ErrorCode::INVALID_TOPOLOGY,
                                "partitionCavityBoundary: coplanar cavity boundary face has no tetrahedron on its far side");
        }

        auto apex0 = queries.findOppositeVertex(*conflictingSide, face[0], face[1], face[2]);
        auto apex1 = queries.findOppositeVertex(*neighbor, face[0], face[1], face[2]);
        if (!apex0 || !apex1)
        {
            OPENLOOM_THROW_CODE(OpenLoom::MeshException,
                                OpenLoom::MeshException::ErrorCode::INVALID_TOPOLOGY,
                                "partitionCavityBoundary: a tetrahedron on a coplanar face does not contain that face");
        }

        partition.splits.push_back({face, *apex0, *neighbor, *apex1});
    }
    return partition;
}

} // namespace

} // namespace Meshing
