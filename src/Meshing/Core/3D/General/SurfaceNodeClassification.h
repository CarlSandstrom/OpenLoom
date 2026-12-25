#pragma once

#include "Common/Types.h"

#include <string>
#include <unordered_map>
#include <unordered_set>

namespace Meshing
{
struct SurfaceMesh3D;
} // namespace Meshing

namespace Topology3D
{
class CompositeSurfaceCollection;
} // namespace Topology3D

namespace Meshing
{

/// Which nodes of a surface mesh may move, and on which CAD surface.
///
/// A node on a CAD curve is fixed, and so is a node under two faces of one
/// composite surface: it lies on the edge the composite dropped between them,
/// so projecting it onto either face would pull it off the other. Every other
/// node of a triangle belongs to the lowest face id among the faces whose
/// triangles list it, so the classification is deterministic. A node in
/// neither map belongs to no triangle.
struct SurfaceNodeClassification
{
    std::unordered_set<NodeId> fixedNodeIds;
    std::unordered_map<NodeId, std::string> nodeToFace;

    static SurfaceNodeClassification of(const SurfaceMesh3D& mesh,
                                        const Topology3D::CompositeSurfaceCollection& composites);
};

} // namespace Meshing
