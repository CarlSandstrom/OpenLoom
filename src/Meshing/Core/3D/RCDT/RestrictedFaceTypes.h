#pragma once

#include "Meshing/Connectivity/EdgeKey.h"
#include "Meshing/Connectivity/FaceKey.h"

#include <string>
#include <unordered_map>
#include <vector>

namespace Meshing
{

/// The restricted-face set: every face RCDT accepted as boundary, against the
/// CAD surface it was classified to. This map IS the surface mesh -- see
/// RCDTMeshExtractor, which copies it out unchanged.
using RestrictedFaceMap = std::unordered_map<FaceKey, std::string, FaceKeyHash>;

/// CAD curve id -> the surfaces that curve bounds, read from the topology by
/// RestrictedFaceAudit::buildEdgeToAdjacentSurfaces(). A seam curve appears twice against
/// its own surface, which is load-bearing -- see
/// RestrictedFaceAudit::findNonManifoldEdges().
using EdgeToAdjacentSurfacesMap = std::unordered_map<std::string, std::vector<std::string>>;

/// How an edge's restricted faces are defective: their coverage departs from
/// what the CAD topology calls for (see
/// RestrictedFaceAudit::findNonManifoldEdges() for the invariant), or two of
/// them are folded onto each other (RestrictedFaceAudit::findFoldedEdges()).
enum class RestrictedEdgeDefect
{
    /// Fewer incident faces than expected: a hole in the surface.
    MissingFace,
    /// More incident faces than expected: the same piece of surface covered
    /// twice.
    ExcessFace,
    /// The expected NUMBER of faces, but restricted to the wrong surfaces --
    /// e.g. two faces on an edge that lies in a surface's interior but that
    /// disagree about which surface, or a curve whose two incident faces
    /// both claim the same one of its two adjacent surfaces.
    SurfaceMismatch,
    /// Two faces on the edge folded flat onto each other, so they overlap.
    /// Read off the geometry, not the face count.
    FoldedFaces
};

/// An edge whose incident restricted faces are defective. surfaceId is the
/// surface the edge is short of a face on when one is missing, the surface of
/// one of the two faces for a fold, otherwise the surface carrying the excess.
struct DefectiveRestrictedEdge
{
    EdgeKey edge;
    std::string surfaceId;
    RestrictedEdgeDefect defect = RestrictedEdgeDefect::MissingFace;
};

} // namespace Meshing
