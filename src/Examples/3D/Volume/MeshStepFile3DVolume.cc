/**
 * @file MeshStepFile3DVolume.cc
 * @brief Volume-mesh any 3D STEP file (OPE-177 stress test).
 *
 * Generic tool, not tied to one part: takes a STEP file path and runs it
 * through VolumeMesher3D with default settings. VolumeMesher3D::mesh()
 * refuses a restricted boundary with holes, so a successful run is itself
 * proof the surface came out watertight.
 */

#include "BoundaryDefectPrinter.h"
#include "Common/Logging.h"
#include "Export/VtkExporter.h"
#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Meshing/Core/3D/Volume/VolumeMesher3D.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "MeshingOptions.h"
#include "Readers/OpenCascade/StepReader3D.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"

#include <algorithm>
#include <filesystem>
#include <iostream>
#include <numbers>
#include <optional>
#include <spdlog/spdlog.h>
#include <string>

constexpr double MAX_ANGLE_BETWEEN_SEGMENTS = std::numbers::pi / 8.0;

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

    auto stepFile = std::string(argv[1]);
    spdlog::info("Loading 3D STEP file: {}", stepFile);

    Readers::StepReader3D reader(stepFile);
    Readers::TopoDS_ShapeConverter converter(reader.getShape());
    auto topology = Topology3D::CompositeTopologyBuilder::build(converter.getTopology(), options->composites);

    auto& qualitySettings = options->qualitySettings;
    Geometry3D::DiscretizationSettings3D discretizationSettings(std::nullopt,
                                                                MAX_ANGLE_BETWEEN_SEGMENTS);

    Meshing::VolumeMesher3D mesher(converter.getGeometryCollection(),
                                   topology,
                                   discretizationSettings,
                                   qualitySettings);
    mesher.mesh();
    BoundaryDefectPrinter::printNarrowSurfaces(std::cout, *mesher.getBoundaryDefects());
    BoundaryDefectPrinter::printUnmeshedSurfaces(std::cout, *mesher.getBoundaryDefects());
    BoundaryDefectPrinter::printAutomaticComposites(std::cout, *mesher.getBoundaryDefects());
    BoundaryDefectPrinter::printRemovedSlits(std::cout, *mesher.getBoundaryDefects());
    BoundaryDefectPrinter::printCompositeDefectCounts(std::cout, options->composites, *mesher.getBoundaryDefects());
    auto& volumeMesh = *mesher.getMesh();

    std::cout << "VolumeMesh3D: " << volumeMesh.nodes.size() << " nodes, "
              << volumeMesh.tetrahedra.size() << " tetrahedra, "
              << volumeMesh.boundaryTriangles.size() << " boundary triangles\n";

    auto outputName = std::filesystem::path(stepFile).stem().string() + "_volume.vtu";
    Export::VtkExporter exporter;
    exporter.writeVolumeMesh(volumeMesh, outputName);
    std::cout << "Exported volume mesh to " << outputName << "\n";

    return 0;
}
