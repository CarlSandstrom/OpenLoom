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
        Meshing::Vector3D edge0 = mesh.nodes[tetrahedron[1].value()] - origin;
        Meshing::Vector3D edge1 = mesh.nodes[tetrahedron[2].value()] - origin;
        Meshing::Vector3D edge2 = mesh.nodes[tetrahedron[3].value()] - origin;
        volume += std::abs(edge0.cross(edge1).dot(edge2)) / 6.0;
    }
    return volume;
}

} // namespace TestSupport
