#pragma once

namespace Meshing
{
struct BoundaryDefectReport3D;
struct VolumeMesh3D;

/**
 * @brief Strategy interface for algorithms that mesh a CAD solid's interior volume.
 *
 * Implemented today by RCDTMesher; lets a top-level dispatcher (VolumeMesher3D)
 * hold an implementation without depending on which algorithm it is.
 */
class IVolumeMesher3D
{
public:
    virtual ~IVolumeMesher3D() = default;

    /// Throws if the CAD model has no closed shell, before meshing starts, or
    /// if the meshed boundary has holes or no triangles at all. A run that lost
    /// only some surfaces returns its mesh, without the body or cavity they
    /// bound, and lists them in BoundaryDefectReport3D::unmeshedSurfaceIds.
    virtual void meshVolume() = 0;

    /// The mesh built by meshVolume(); nullptr until it has run.
    virtual const VolumeMesh3D* getVolumeMesh() const = 0;

    /// The boundary defects and unmeshed surfaces of the last run's mesh
    /// (BoundaryDefectReport3D::isClean() when there are none); nullptr until a
    /// run has audited its boundary. Still set when meshVolume() refused the
    /// boundary, with no node IDs then, as no mesh exists.
    virtual const BoundaryDefectReport3D* getBoundaryDefects() const = 0;
};

} // namespace Meshing
