#pragma once

namespace Meshing
{
struct BoundaryDefectReport3D;
struct SurfaceMesh3D;

/**
 * @brief Strategy interface for algorithms that mesh a CAD solid's boundary surfaces.
 *
 * Implemented today by RCDTMesher; lets the top-level SurfaceMesher3D
 * hold an implementation without depending on which algorithm it is.
 */
class ISurfaceMesher3D
{
public:
    virtual ~ISurfaceMesher3D() = default;

    /// Throws if two triangles are folded onto each other, or if no surface
    /// received any triangles. A run that lost only some surfaces returns its
    /// mesh and lists them in BoundaryDefectReport3D::unmeshedSurfaceIds.
    virtual void meshSurface() = 0;

    /// The mesh built by meshSurface(); nullptr until it has run.
    virtual const SurfaceMesh3D* getSurfaceMesh() const = 0;

    /// The boundary defects and unmeshed surfaces of the last run's mesh
    /// (BoundaryDefectReport3D::isClean() when there are none); nullptr until a
    /// run has audited its boundary. Still set when meshSurface() refused the
    /// mesh. Node IDs refer to the mesh that run produced, and are unset when
    /// there is none.
    virtual const BoundaryDefectReport3D* getBoundaryDefects() const = 0;
};

} // namespace Meshing
