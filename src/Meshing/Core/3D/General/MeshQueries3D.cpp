#include "Meshing/Core/3D/General/MeshQueries3D.h"
#include "Meshing/Connectivity/FaceKey.h"
#include "Meshing/Core/3D/General/RegularPredicates3D.h"
#include "Meshing/Core/3D/General/RobustPredicates3D.h"
#include "Meshing/Data/3D/Node3D.h"
#include "Meshing/Data/Base/MeshConnectivity.h"
#include <algorithm>
#include <array>
#include <deque>
#include <map>
#include <unordered_set>

namespace Meshing
{

namespace
{

std::optional<ElementId> findContainingTetrahedron(const Point3D& point,
                                                   NodeId searchStart,
                                                   const MeshData3D& meshData,
                                                   const MeshConnectivity& connectivity);
std::optional<ElementId> walkToPoint(const Point3D& point,
                                     ElementId start,
                                     const MeshData3D& meshData,
                                     const MeshConnectivity& connectivity);
bool conflicts(const TetrahedronElement& tetrahedron, const Point3D& point, double pointWeight, const MeshData3D& meshData);
bool containsPoint(const TetrahedronElement& tetrahedron, const Point3D& point, const MeshData3D& meshData);
std::array<Point3D, 4> cornersOf(const TetrahedronElement& tetrahedron, const MeshData3D& meshData);
int orientationOf(const std::array<Point3D, 4>& corners);
std::optional<size_t> findFaceWithPointBeyond(const Point3D& point, const std::array<Point3D, 4>& corners, int orientation);
ElementId neighbourAcross(const std::array<NodeId, 3>& face, ElementId elementId, const MeshConnectivity& connectivity);

} // namespace

MeshQueries3D::MeshQueries3D(const MeshData3D& meshData, const MeshConnectivity& connectivity) :
    meshData_(meshData),
    connectivity_(connectivity)
{
}

std::vector<ElementId> MeshQueries3D::findConflictingTetrahedra(const Point3D& point, double pointWeight, NodeId searchStart) const
{
    auto containing = findContainingTetrahedron(point, searchStart, meshData_, connectivity_);
    if (!containing) return {};

    // When the point lies on a shared face, edge or vertex, several tetrahedra
    // contain it, and any of them will do as the start: the orthospheres of two
    // that share a face have the same power everywhere in its plane, so either
    // both conflict with a point on that face or neither does.
    std::vector<ElementId> region;
    std::unordered_set<ElementId> visited{*containing};
    std::deque<ElementId> pending{*containing};
    while (!pending.empty())
    {
        auto elementId = pending.front();
        pending.pop_front();
        auto& tetrahedron = dynamic_cast<const TetrahedronElement&>(*meshData_.getElement(elementId));
        if (!conflicts(tetrahedron, point, pointWeight, meshData_)) continue;
        region.push_back(elementId);
        for (auto& face : tetrahedron.getFaces())
        {
            auto neighbour = neighbourAcross(face, elementId, connectivity_);
            if (neighbour != ElementId::INVALID && visited.insert(neighbour).second) pending.push_back(neighbour);
        }
    }
    return region;
}

std::vector<std::array<NodeId, 3>>
MeshQueries3D::findCavityBoundary(const std::vector<ElementId>& conflictingIndices) const
{
    std::map<FaceKey, size_t> faceCount;
    std::map<FaceKey, std::array<NodeId, 3>> faceOrientation;

    for (ElementId tetId : conflictingIndices)
    {
        auto element = meshData_.getElement(tetId);
        auto tet = dynamic_cast<const TetrahedronElement*>(element);
        if (!tet) continue;

        for (auto& face : tet->getFaces())
        {
            FaceKey key(face[0], face[1], face[2]);
            faceCount[key]++;
            // First occurrence wins; a boundary face occurs only once
            faceOrientation.try_emplace(key, face);
        }
    }

    // A boundary face is not shared with another conflicting tetrahedron
    std::vector<std::array<NodeId, 3>> boundary;
    for (const auto& [faceKey, count] : faceCount)
    {
        if (count == 1)
        {
            boundary.push_back(faceOrientation[faceKey]);
        }
    }

    return boundary;
}

std::vector<ElementId> MeshQueries3D::findTetrahedraWithFace(NodeId nodeId1, NodeId nodeId2, NodeId nodeId3) const
{
    std::vector<ElementId> result;
    auto [element0, element1] = connectivity_.getFaceElements(FaceKey(nodeId1, nodeId2, nodeId3));
    for (auto elementId : {element0, element1})
        if (elementId != ElementId::INVALID) result.push_back(elementId);
    return result;
}

std::optional<NodeId> MeshQueries3D::findOppositeVertex(ElementId tetId, NodeId faceNode1, NodeId faceNode2, NodeId faceNode3) const
{
    auto element = meshData_.getElement(tetId);
    auto tet = dynamic_cast<const TetrahedronElement*>(element);
    if (!tet) return std::nullopt;

    for (NodeId nodeId : tet->getNodeIds())
    {
        if (nodeId != faceNode1 && nodeId != faceNode2 && nodeId != faceNode3) return nodeId;
    }
    return std::nullopt;
}

namespace
{

/// A tetrahedron that contains point, on its boundary included.
std::optional<ElementId> findContainingTetrahedron(const Point3D& point,
                                                   NodeId searchStart,
                                                   const MeshData3D& meshData,
                                                   const MeshConnectivity& connectivity)
{
    auto& elements = meshData.getElements();
    if (elements.empty()) return std::nullopt;

    auto& startElements = connectivity.getNodeElements(searchStart);
    auto start = startElements.empty() ? elements.begin()->first : startElements.front();
    if (auto containing = walkToPoint(point, start, meshData, connectivity)) return containing;

    // The mesh need not be convex, so a walk that left it does not prove that point is outside.
    for (auto& [elementId, element] : elements)
    {
        if (containsPoint(dynamic_cast<const TetrahedronElement&>(*element), point, meshData)) return elementId;
    }
    return std::nullopt;
}

/// The tetrahedron that contains point, reached from start by crossing, at each
/// step, the first face with point strictly beyond it. nullopt when the walk
/// leaves the mesh, meets a flat tetrahedron or goes round in a circle (more
/// steps than there are tetrahedra).
std::optional<ElementId> walkToPoint(const Point3D& point,
                                     ElementId start,
                                     const MeshData3D& meshData,
                                     const MeshConnectivity& connectivity)
{
    auto current = start;
    for (size_t step = 0; step < meshData.getElementCount(); ++step)
    {
        if (current == ElementId::INVALID) return std::nullopt;

        auto& tetrahedron = dynamic_cast<const TetrahedronElement&>(*meshData.getElement(current));
        auto corners = cornersOf(tetrahedron, meshData);
        auto orientation = orientationOf(corners);
        if (orientation == 0) return std::nullopt;

        auto faceIndex = findFaceWithPointBeyond(point, corners, orientation);
        if (!faceIndex) return current;

        current = neighbourAcross(tetrahedron.getFace(*faceIndex), current, connectivity);
    }
    return std::nullopt;
}

/// Decided by the sign of an exact determinant, not by an explicit
/// circumcenter and radius: for a nearly flat tetrahedron the circumcenter is
/// the solution of a nearly singular system and can be wrong by orders of
/// magnitude (OPE-159).
bool conflicts(const TetrahedronElement& tetrahedron, const Point3D& point, double pointWeight, const MeshData3D& meshData)
{
    auto& nodeIds = tetrahedron.getNodeIds();
    auto node0 = meshData.getNode(nodeIds[0]);
    auto node1 = meshData.getNode(nodeIds[1]);
    auto node2 = meshData.getNode(nodeIds[2]);
    auto node3 = meshData.getNode(nodeIds[3]);
    return RegularPredicates3D::insidePointOrthosphere(
        node0->getCoordinates(), node0->getWeight(),
        node1->getCoordinates(), node1->getWeight(),
        node2->getCoordinates(), node2->getWeight(),
        node3->getCoordinates(), node3->getWeight(),
        point, pointWeight);
}

/// Whether point lies inside tetrahedron or on its boundary, exactly.
bool containsPoint(const TetrahedronElement& tetrahedron, const Point3D& point, const MeshData3D& meshData)
{
    auto corners = cornersOf(tetrahedron, meshData);
    auto orientation = orientationOf(corners);
    return orientation != 0 && !findFaceWithPointBeyond(point, corners, orientation);
}

std::array<Point3D, 4> cornersOf(const TetrahedronElement& tetrahedron, const MeshData3D& meshData)
{
    auto& nodeIds = tetrahedron.getNodeIds();
    std::array<Point3D, 4> corners;
    for (size_t i = 0; i < 4; ++i)
        corners[i] = meshData.getNode(nodeIds[i])->getCoordinates();
    return corners;
}

int orientationOf(const std::array<Point3D, 4>& corners)
{
    return RobustPredicates3D::orientationSign(corners[0], corners[1], corners[2], corners[3]);
}

/// The first face of the tetrahedron, by index, with point strictly on its far
/// side; nullopt when point is inside the tetrahedron or on its boundary. Face
/// i is the one opposite corner i, as in TetrahedronElement::getFace().
std::optional<size_t> findFaceWithPointBeyond(const Point3D& point, const std::array<Point3D, 4>& corners, int orientation)
{
    for (size_t i = 0; i < 4; ++i)
    {
        auto replaced = corners;
        replaced[i] = point;
        if (orientationOf(replaced) == -orientation) return i;
    }
    return std::nullopt;
}

/// ElementId::INVALID when nothing lies on the other side of face.
ElementId neighbourAcross(const std::array<NodeId, 3>& face, ElementId elementId, const MeshConnectivity& connectivity)
{
    auto& [element0, element1] = connectivity.getFaceElements(FaceKey(face));
    return element0 == elementId ? element1 : element0;
}

} // namespace

} // namespace Meshing
