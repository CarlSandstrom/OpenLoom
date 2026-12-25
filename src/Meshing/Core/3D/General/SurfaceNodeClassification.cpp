#include "Meshing/Core/3D/General/SurfaceNodeClassification.h"

#include "Meshing/Data/3D/SurfaceMesh3D.h"
#include "Topology/CompositeSurfaceCollection.h"

namespace Meshing
{

namespace
{

std::unordered_set<NodeId> collectFixedNodeIds(const SurfaceMesh3D& mesh,
                                               const Topology3D::CompositeSurfaceCollection& composites);
std::unordered_map<NodeId, std::string> buildNodeToFaceMap(const SurfaceMesh3D& mesh);

} // namespace

SurfaceNodeClassification SurfaceNodeClassification::of(const SurfaceMesh3D& mesh,
                                                        const Topology3D::CompositeSurfaceCollection& composites)
{
    return SurfaceNodeClassification{collectFixedNodeIds(mesh, composites), buildNodeToFaceMap(mesh)};
}

namespace
{

std::unordered_set<NodeId> collectFixedNodeIds(const SurfaceMesh3D& mesh,
                                               const Topology3D::CompositeSurfaceCollection& composites)
{
    std::unordered_set<NodeId> fixed;
    for (const auto& [edgeId, nodeIds] : mesh.edgeNodeIds)
        for (auto nodeId : nodeIds)
            fixed.insert(nodeId);
    if (composites.empty()) return fixed;

    std::unordered_map<NodeId, std::unordered_map<std::string, std::string>> firstFaceByComposite;
    for (const auto& [faceId, triangleIndices] : mesh.faceTriangleIds)
    {
        auto& compositeId = composites.getCompositeId(faceId);
        for (auto triangleIndex : triangleIndices)
            for (auto nodeId : mesh.triangles[triangleIndex])
            {
                auto [entry, inserted] = firstFaceByComposite[nodeId].emplace(compositeId, faceId);
                if (!inserted && entry->second != faceId) fixed.insert(nodeId);
            }
    }
    return fixed;
}

std::unordered_map<NodeId, std::string> buildNodeToFaceMap(const SurfaceMesh3D& mesh)
{
    std::unordered_map<NodeId, std::string> nodeToFace;
    for (const auto& [faceId, triangleIndices] : mesh.faceTriangleIds)
        for (auto triangleIndex : triangleIndices)
            for (auto nodeId : mesh.triangles[triangleIndex])
                nodeToFace.emplace(nodeId, faceId);
    return nodeToFace;
}

} // namespace

} // namespace Meshing
