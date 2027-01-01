/**
 * @file MeshStepFile3DSurface.cc
 * @brief Surface-mesh any 3D STEP file (OPE-177 stress test).
 *
 * Generic tool, not tied to one part: takes a STEP file path and runs it
 * through SurfaceMesher3D with default settings, reporting node/triangle
 * counts on success.
 */

#include "BoundaryDefectPrinter.h"
#include "Common/Logging.h"
#include "Export/VtkExporter.h"
#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Meshing/Core/3D/Surface/SurfaceMesher3D.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "MeshingOptions.h"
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
    auto options = MeshingOptions::parse({argv + std::min(argc, 2), argv + argc});
    if (argc < 2 || !options)
    {
        std::cerr << "Usage: " << argv[0] << " <step-file> " << MeshingOptions::COMPOSITE_USAGE << " "
                  << MeshingOptions::QUALITY_USAGE << std::endl;
        return 1;
    }

    Common::initializeLogging();

    std::string stepFile = argv[1];
    spdlog::info("Loading 3D STEP file: {}", stepFile);

    Readers::StepReader3D reader(stepFile);
    Readers::TopoDS_ShapeConverter converter(reader.getShape());
    auto topology = Topology3D::CompositeTopologyBuilder::build(converter.getTopology(), options->composites);

    auto& qualitySettings = options->qualitySettings;
    Geometry3D::DiscretizationSettings3D discretizationSettings(std::nullopt, std::numbers::pi / 8.0);

    Meshing::SurfaceMesher3D mesher(converter.getGeometryCollection(),
                                    topology,
                                    discretizationSettings,
                                    qualitySettings);
    mesher.mesh();
    BoundaryDefectPrinter::printNarrowSurfaces(std::cout, *mesher.getBoundaryDefects());
    BoundaryDefectPrinter::printUnmeshedSurfaces(std::cout, *mesher.getBoundaryDefects());
    BoundaryDefectPrinter::printAutomaticComposites(std::cout, *mesher.getBoundaryDefects());
    BoundaryDefectPrinter::printRemovedSlits(std::cout, *mesher.getBoundaryDefects());
    BoundaryDefectPrinter::printCompositeDefectCounts(std::cout, options->composites, *mesher.getBoundaryDefects());
    auto& surfaceMesh = *mesher.getMesh();

    std::cout << "SurfaceMesh3D: " << surfaceMesh.nodes.size() << " nodes, "
              << surfaceMesh.triangles.size() << " triangles\n";

    std::string outputName = std::filesystem::path(stepFile).stem().string() + "_surface.vtu";
    Export::VtkExporter exporter;
    exporter.writeSurfaceMesh(surfaceMesh, outputName);
    std::cout << "Exported surface mesh to " << outputName << "\n";

    return 0;
}
