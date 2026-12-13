#pragma once

#include <string>

namespace Geometry3D
{
class GeometryCollection3D;
} // namespace Geometry3D

namespace Topology3D
{
class Topology3D;
} // namespace Topology3D

namespace Meshing
{
struct SurfaceMesh3DQualitySettings;
} // namespace Meshing

/// Runs the surface mesher for the 3D examples that compare two runs.
class SurfaceMeshExample
{
public:
    /// Meshes the surface at the examples' discretization (pi/8 tangent
    /// angle, 2 samples per surface direction), prints its size, boundary
    /// defect count, narrow surfaces and automatic composites, and writes
    /// <name>3D.vtu and the <name> TSV tables.
    static void meshAndExport(const Geometry3D::GeometryCollection3D& geometry,
                              const Topology3D::Topology3D& topology,
                              const Meshing::SurfaceMesh3DQualitySettings& qualitySettings,
                              const std::string& name);
};
