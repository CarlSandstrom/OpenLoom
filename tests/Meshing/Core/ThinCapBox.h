#pragma once

#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "Meshing/Data/3D/VolumeMesh3D.h"

namespace TestSupport
{

/// The model of `src/Examples/3D/Volume/ThinCapBoxVolume.cc`, a 10 mm box with
/// a pocket cut from below that leaves a 1 mm cap, meshed as a volume with the
/// example's discretization and the given quality settings. Without exudation
/// its cap is full of slivers, down to 0 degrees.
///
/// Duplicated from the example rather than shared with it, for the reason
/// given in SaddleShape.h; the two must stay in step.
Meshing::VolumeMesh3D meshThinCapBox(const Meshing::SurfaceMesh3DQualitySettings& quality);

/// The smallest dihedral angle over the mesh's tetrahedra, in degrees.
double worstDihedralAngle(const Meshing::VolumeMesh3D& mesh);

} // namespace TestSupport
