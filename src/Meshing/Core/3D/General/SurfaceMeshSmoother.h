#pragma once

#include "Common/Types.h"

#include <array>
#include <cstddef>
#include <vector>

namespace Meshing
{
struct SurfaceMesh3D;
} // namespace Meshing

namespace Geometry3D
{
class GeometryCollection3D;
} // namespace Geometry3D

namespace Topology3D
{
class CompositeSurfaceCollection;
} // namespace Topology3D

namespace Meshing
{

/// Post-processing quality pass for output surface meshes.
///
/// Moves each interior (non-boundary) vertex toward the centroid of its mesh
/// neighbors and re-projects it onto its owning CAD surface, repeated for a
/// fixed number of iterations. Vertices on a CAD edge or corner (present in
/// any SurfaceMesh3D::edgeNodeIds entry) are never moved, since their
/// position is fixed by the boundary curve they belong to.
///
/// A vertex under two faces of one composite surface is never moved either.
/// It lies on the edge the composite dropped between them, so projecting it
/// onto either face would pull it off the other.
///
/// Delaunay refinement on a curved surface does not reliably converge to
/// FEM-quality elements on its own: protected facets are exempt from the
/// angle criterion (SurfaceFacetCriteria) — this smoothing pass
/// is the standard follow-up production meshers (Gmsh, Netgen) use to
/// improve minimum angle without changing mesh topology.
///
/// Each iteration is two phases. The first proposes a new position for every
/// movable node, all read off the positions the iteration started from. The
/// second hands the proposal to a TetrahedronInversionGuard: when the surface
/// bounds a volume mesh its nodes are shared with the tetrahedra, and a move
/// that is harmless for the surface can turn an adjacent tetrahedron inside
/// out, so the guard undoes the moves that would. The second phase also
/// undoes the moves that would leave a triangle with a smaller angle than it
/// had and than the worst triangle had: a Laplacian move does not always
/// improve angles, and a sweep must never lower the worst one.
class SurfaceMeshSmoother
{
public:
    /// Smooths mesh in place, running the given number of Laplacian sweeps.
    /// tetrahedra index into mesh.nodes and must not be inverted by any sweep,
    /// nor pushed below sliverAngleDegrees and made worse (0: no sliver
    /// guard); empty when the surface bounds no volume mesh.
    static void smooth(const Geometry3D::GeometryCollection3D& geometry,
                       const Topology3D::CompositeSurfaceCollection& composites,
                       SurfaceMesh3D& mesh,
                       std::size_t iterations,
                       const std::vector<std::array<NodeId, 4>>& tetrahedra,
                       double sliverAngleDegrees);
};

} // namespace Meshing
