#pragma once

#include "Common/Types.h"

#include <array>
#include <vector>

namespace Meshing
{
struct SurfaceMesh3D;
struct SurfaceMesh3DQualitySettings;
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

/**
 * @brief Moves the vertices of slivers to raise their smallest dihedral
 * angle, keeping the connectivity of every tetrahedron and surface triangle.
 *
 * The fixed-connectivity counterpart of CGAL's perturb_mesh_3: a vertex inside
 * the volume moves freely, a vertex on a surface moves along its CAD surface,
 * and a vertex on a curve, or under two faces of one composite, never moves.
 * A move is kept only if no tetrahedron around the vertex inverts and their
 * smallest dihedral angle rises. A surface triangle around the vertex may lose
 * angle only while it stays at or above the surface angle bound
 * (minAngleDegrees): an "only if no worse" rule blocked most moves, since
 * nearly every sliver vertex lies on the surface.
 *
 * Each vertex tries steps along the gradient of its worst tetrahedron's
 * smallest angle and keeps the best. Nothing is random and every loop follows
 * element and node order, so the result is reproducible on any platform.
 */
class SliverPerturber
{
public:
    /// Moves the vertices of the tetrahedra whose smallest dihedral angle is
    /// below quality.sliverDihedralAngleDegrees, worst first, at most one
    /// vertex of each per pass, for at most quality.sliverPerturbationPasses
    /// passes. tetrahedra index into mesh.nodes.
    static void perturb(const Geometry3D::GeometryCollection3D& geometry,
                        const Topology3D::CompositeSurfaceCollection& composites,
                        SurfaceMesh3D& mesh,
                        const std::vector<std::array<NodeId, 4>>& tetrahedra,
                        const SurfaceMesh3DQualitySettings& quality);
};

} // namespace Meshing
