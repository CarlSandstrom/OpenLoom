/**
 * @file MeshStepFile3DSurface.cc
 * @brief Surface-mesh any 3D STEP file (OPE-177 stress test).
 *
 * Generic tool, not tied to one part: takes a STEP file path and runs it
 * through SurfaceMesher3D with default settings, reporting node/triangle
 * counts on success.
 */

#include "Common/Logging.h"
#include "CompositeSurfaceArguments.h"
#include "Export/VtkExporter.h"
#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Meshing/Core/3D/Surface/SurfaceMesher3D.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "Readers/OpenCascade/StepReader3D.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"

#include <algorithm>
#include <filesystem>
#include <iostream>
#include <numbers>
#include <spdlog/spdlog.h>
#include <string>

int main(int argc, char* argv[])
{
    auto composites = CompositeSurfaceArguments::parse({argv + std::min(argc, 2), argv + argc});
    if (argc < 2 || !composites)
    {
        std::cerr << "Usage: " << argv[0] << " <step-file> [--composite <id>=<face>,<face>,...]..." << std::endl;
        return 1;
    }

    Common::initializeLogging();

    std::string stepFile = argv[1];
    spdlog::info("Loading 3D STEP file: {}", stepFile);

    Readers::StepReader3D reader(stepFile);
    Readers::TopoDS_ShapeConverter converter(reader.getShape());
    auto topology = Topology3D::CompositeTopologyBuilder::build(converter.getTopology(), *composites);

    Geometry3D::DiscretizationSettings3D discretizationSettings(std::nullopt, std::numbers::pi / 8.0, 2);

    Meshing::SurfaceMesher3D mesher(converter.getGeometryCollection(),
                                    topology,
                                    discretizationSettings,
                                    Meshing::SurfaceMesh3DQualitySettings{});
    mesher.mesh();
    CompositeSurfaceArguments::printDefects(std::cout, *composites, *mesher.getBoundaryDefects());
    auto& surfaceMesh = *mesher.getMesh();

    std::cout << "SurfaceMesh3D: " << surfaceMesh.nodes.size() << " nodes, "
              << surfaceMesh.triangles.size() << " triangles\n";

    std::string outputName = std::filesystem::path(stepFile).stem().string() + "_surface.vtu";
    Export::VtkExporter exporter;
    exporter.writeSurfaceMesh(surfaceMesh, outputName);
    std::cout << "Exported surface mesh to " << outputName << "\n";

    return 0;
}
