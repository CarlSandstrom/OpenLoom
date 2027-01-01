#pragma once

#include "Meshing/Data/3D/VolumeMesh3D.h"

namespace TestSupport
{

/// The summed volume of the mesh's tetrahedra.
double computeVolume(const Meshing::VolumeMesh3D& mesh);

} // namespace TestSupport
