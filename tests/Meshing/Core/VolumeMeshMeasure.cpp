#include "VolumeMeshMeasure.h"

#include <cmath>

namespace TestSupport
{

double computeVolume(const Meshing::VolumeMesh3D& mesh)
{
    double volume = 0.0;
    for (auto& tetrahedron : mesh.tetrahedra)
    {
        auto& origin = mesh.nodes[tetrahedron[0].value()];
        Meshing::Vector3D first = mesh.nodes[tetrahedron[1].value()] - origin;
        Meshing::Vector3D second = mesh.nodes[tetrahedron[2].value()] - origin;
        Meshing::Vector3D third = mesh.nodes[tetrahedron[3].value()] - origin;
        volume += std::abs(first.cross(second).dot(third)) / 6.0;
    }
    return volume;
}

} // namespace TestSupport
