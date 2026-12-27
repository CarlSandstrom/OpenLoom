#include "SurfaceMeshExample.h"

#include "BoundaryDefectPrinter.h"
#include "Export/TsvExporter.h"
#include "Export/VtkExporter.h"
#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Meshing/Core/3D/Surface/SurfaceMesher3D.h"
#include "Meshing/Data/3D/BoundaryDefectReport3D.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"

#include <iostream>
#include <numbers>
#include <optional>

void SurfaceMeshExample::meshAndExport(const Geometry3D::GeometryCollection3D& geometry,
                                       const Topology3D::Topology3D& topology,
                                       const Meshing::SurfaceMesh3DQualitySettings& qualitySettings,
                                       const std::string& name)
{
    Geometry3D::DiscretizationSettings3D settings(std::nullopt, std::numbers::pi / 8.0);
    Meshing::SurfaceMesher3D mesher(geometry, topology, settings, qualitySettings);
    mesher.mesh();
    auto& surfaceMesh = *mesher.getMesh();
    std::cout << "SurfaceMesh3D: " << surfaceMesh.nodes.size() << " nodes, " << surfaceMesh.triangles.size()
              << " triangles, " << surfaceMesh.faceTriangleIds.size() << " faces\n";
    BoundaryDefectPrinter::printDefectCount(std::cout, *mesher.getBoundaryDefects());
    BoundaryDefectPrinter::printNarrowSurfaces(std::cout, *mesher.getBoundaryDefects());
    BoundaryDefectPrinter::printUnmeshedSurfaces(std::cout, *mesher.getBoundaryDefects());
    BoundaryDefectPrinter::printAutomaticComposites(std::cout, *mesher.getBoundaryDefects());

    Export::VtkExporter exporter;
    exporter.writeSurfaceMesh(surfaceMesh, name + "3D.vtu");
    std::cout << "Exported surface mesh to " << name << "3D.vtu (color by SurfaceID)\n";
    Export::TsvExporter::writeSurfaceMesh(surfaceMesh, name);
}
