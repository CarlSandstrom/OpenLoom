#pragma once

#include "Meshing/Core/3D/RCDT/RestrictedFaceTypes.h"

#include <string>
#include <vector>

namespace Topology3D
{
class CompositeSurfaceCollection;
class Topology3D;
} // namespace Topology3D

namespace Meshing
{
class MeshData3D;
} // namespace Meshing

namespace Meshing
{

/**
 * @brief Checks the restricted-face set for defects: edges whose face count
 * departs from what the CAD topology calls for (findNonManifoldEdges()),
 * edges carrying two faces folded onto each other (findFoldedEdges()), and
 * surfaces without any face (findUnmeshedSurfaces()).
 * RCDTMesher::meshVolume() refuses a boundary with a face missing,
 * RCDTMesher::meshSurface() one with a fold, and both one without any face.
 *
 * Free functions rather than a class: everything here is a pure function of
 * the restricted-face set plus the topology lookup and the node coordinates,
 * so there is no state worth owning.
 *
 * Read-only and downstream of restriction: it reads the face set, it never
 * asks whether a face should have been in it, and it removes nothing -- the
 * old post-hoc chord and flap removal went with the RestrictedTriangulation
 * path (OPE-186), whose defects it repaired.
 */
namespace RestrictedFaceAudit
{

/// Every CAD curve against the surfaces it bounds, read from the topology: the
/// lookup findNonManifoldEdges() reads its expected counts from. A surface in a
/// composite is listed by the composite's id.
EdgeToAdjacentSurfacesMap buildEdgeToAdjacentSurfaces(const Topology3D::Topology3D& topology);

/// Every edge whose incident restricted faces do not match what the CAD
/// topology calls for there. A restricted set that satisfies the invariant
/// everywhere (what AmbientTetrahedronClassifier's flood fill requires, and
/// what a correct RCDT run should eventually produce) returns an empty vector.
///
/// The invariant is per-edge and depends on whether the edge lies ON a model
/// curve -- i.e. its two nodes are chain-adjacent along one, per meshData's
/// CurveSegmentManager:
///
///  * On a curve: exactly one incident face per surface adjacent to that
///    curve, as listed by Topology3D::Edge3D::getAdjacentSurfaceIds().
///    Two for an ordinary crease, one for a free boundary, and THREE OR
///    MORE at a junction where that many surfaces meet.
///  * Not on a curve (a surface interior, or a chord skipping a curve's
///    own sample points): exactly 2 incident faces, both restricted to
///    the same surface.
///
/// This is deliberately NOT the flat "every edge has exactly 2 faces" test it
/// replaces. That test states a closed-2-manifold requirement the models this
/// library targets do not all satisfy: in a conformal multi-material model --
/// a polycrystal or multiphase microstructure -- grain boundaries meet along
/// TRIPLE LINES where three boundary patches share one edge, and at quadruple
/// points where four triple lines meet. Three faces on such an edge is the
/// equilibrium configuration, not a defect, and Edge3D has always documented
/// its adjacency list as "usually 2, can be 1 (boundary) or >2
/// (non-manifold)". Reading the expected count off the topology rather than
/// assuming 2 is what lets a legitimate junction and an over-acceptance flap
/// be told apart.
///
/// The distinction also matters for the flap itself: the count test lumps
/// holes, duplicates and (in future) junctions into one number, so it cannot
/// serve as a quality gate, and any repair of the "keep the best 2, drop the
/// rest" shape built on it would silently destroy triple lines. See OPE-184.
///
/// Surfaces are compared by composite id: faces on two members of one
/// composite count as one surface, and a reported surfaceId is a composite id.
std::vector<DefectiveRestrictedEdge> findNonManifoldEdges(
    const RestrictedFaceMap& restrictedFaces,
    const EdgeToAdjacentSurfacesMap& edgeToAdjacentSurfaces,
    const Topology3D::CompositeSurfaceCollection& composites,
    const MeshData3D& meshData);

/// Every edge carrying two restricted faces folded flat onto each other: the
/// angle between them about the edge is under 1 degree, so they cover the same
/// piece of surface -- as when a near-flat tetrahedron has all four of its
/// faces restricted. The count can be right on such an edge, so
/// findNonManifoldEdges() does not see it. The faces may be on any surfaces and
/// the edge may carry any number of them: a junction of many surfaces is legal,
/// two faces lying on top of each other is not.
///
/// Exempt is a pair on an edge along a CAD curve whose faces lie on two
/// different surfaces both adjacent to that curve: the CAD may close to a
/// knife edge there. edgeToAdjacentSurfaces is buildEdgeToAdjacentSurfaces()'s
/// lookup. Surfaces are compared by composite id, and a reported surfaceId is
/// the composite id of one face of the folded pair.
std::vector<DefectiveRestrictedEdge> findFoldedEdges(const RestrictedFaceMap& restrictedFaces,
                                                     const EdgeToAdjacentSurfacesMap& edgeToAdjacentSurfaces,
                                                     const Topology3D::CompositeSurfaceCollection& composites,
                                                     const MeshData3D& meshData);

/// Every surface of the topology that no restricted face lies on, by composite
/// id, sorted. The edge checks above see a lost surface only through a
/// neighbour's face on a shared curve, so they miss one that has no neighbour
/// or whose neighbours are lost too. A composite counts as meshed as
/// soon as one member has a face: a narrow member may well get none.
std::vector<std::string> findUnmeshedSurfaces(const RestrictedFaceMap& restrictedFaces,
                                              const Topology3D::Topology3D& topology);

} // namespace RestrictedFaceAudit

} // namespace Meshing
