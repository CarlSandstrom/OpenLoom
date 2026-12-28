/**
 * @file MeshStepFileReport.cc
 * @brief Mesh one STEP file, surface or volume, and write its figures to a report file.
 *
 * The C++ half of scripts/stress-test.py, which runs it once per file
 * and turns the reports into a table. The report has one `key<TAB>value` line
 * per figure, flushed as soon as the figure is known, so a run that is killed
 * leaves what it had. No mesh is written.
 */

#include "Common/Exceptions/Exception.h"
#include "Common/Logging.h"
#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Meshing/Core/3D/General/SliverFinder.h"
#include "Meshing/Core/3D/Surface/SurfaceMesher3D.h"
#include "Meshing/Core/3D/Volume/VolumeMesher3D.h"
#include "Meshing/Data/3D/BoundaryDefectReport3D.h"
#include "MeshingOptions.h"
#include "Readers/OpenCascade/StepReader3D.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"

#include <Standard_OutOfMemory.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>

#include <algorithm>
#include <fstream>
#include <iostream>
#include <new>
#include <numbers>
#include <optional>
#include <ostream>
#include <string>

namespace
{

// scripts/stress-test.py turns these into outcomes, and the keys written below
// into columns.
constexpr int EXIT_WRONG_USAGE = 2;
constexpr int EXIT_REFUSED = 3;
constexpr int EXIT_OUT_OF_MEMORY = 4;

constexpr const char* SURFACE_MODE = "surface";
constexpr const char* VOLUME_MODE = "volume";

constexpr int FIRST_OPTION_INDEX = 4;

constexpr double MAX_ANGLE_BETWEEN_SEGMENTS = std::numbers::pi / 8.0;

/// The same for every row of the table, whatever the mesher's settings are.
constexpr double SLIVER_ANGLE_DEGREES = 15.0;
/// Above every dihedral angle, so SliverFinder lists all tetrahedra.
constexpr double ANY_ANGLE_DEGREES = 360.0;

void meshAndReport(const std::string& mode,
                   const std::string& stepFile,
                   const MeshingOptions& options,
                   std::ostream& figures);
template <typename Mesher>
void meshAndReportDefects(Mesher& mesher, std::ostream& figures);
void reportDefects(const Meshing::BoundaryDefectReport3D& defectReport, std::ostream& figures);
void reportTetrahedronQuality(const Meshing::VolumeMesh3D& mesh, std::ostream& figures);
template <typename Value>
void writeFigure(std::ostream& figures, const std::string& key, const Value& value);
std::string toOneCell(std::string text);

} // namespace

int main(int argc, char* argv[])
{
    auto options = MeshingOptions::parse({argv + std::min(argc, FIRST_OPTION_INDEX), argv + argc});
    std::string mode = argc > 1 ? argv[1] : "";
    if (argc < FIRST_OPTION_INDEX || !options || (mode != SURFACE_MODE && mode != VOLUME_MODE))
    {
        std::cerr << "Usage: " << argv[0] << " <" << SURFACE_MODE << "|" << VOLUME_MODE
                  << "> <step-file> <report-file> " << MeshingOptions::COMPOSITE_USAGE << " "
                  << MeshingOptions::QUALITY_USAGE << std::endl;
        return EXIT_WRONG_USAGE;
    }
    std::string stepFile = argv[2];
    std::string reportFile = argv[3];
    std::ofstream report(reportFile);
    if (!report)
    {
        std::cerr << "Cannot write the report file " << reportFile << std::endl;
        return EXIT_WRONG_USAGE;
    }

    Common::initializeLogging();

    // Any other exception escapes on purpose: it is not a refusal, and the
    // abort makes it a crash in the table.
    try
    {
        meshAndReport(mode, stepFile, *options, report);
    }
    catch (const OpenLoom::Exception& exception)
    {
        writeFigure(report, "message", toOneCell(exception.message()));
        return EXIT_REFUSED;
    }
    catch (const std::bad_alloc&)
    {
        return EXIT_OUT_OF_MEMORY;
    }
    catch (const Standard_OutOfMemory&)
    {
        return EXIT_OUT_OF_MEMORY;
    }
    return 0;
}

namespace
{

void meshAndReport(const std::string& mode,
                   const std::string& stepFile,
                   const MeshingOptions& options,
                   std::ostream& figures)
{
    Readers::StepReader3D reader(stepFile);
    TopTools_IndexedMapOfShape solids;
    TopExp::MapShapes(reader.getShape(), TopAbs_SOLID, solids);
    writeFigure(figures, "solids", solids.Extent());

    Readers::TopoDS_ShapeConverter converter(reader.getShape());
    auto topology = Topology3D::CompositeTopologyBuilder::build(converter.getTopology(), options.composites);
    Geometry3D::DiscretizationSettings3D discretizationSettings(std::nullopt, MAX_ANGLE_BETWEEN_SEGMENTS);

    if (mode == SURFACE_MODE)
    {
        Meshing::SurfaceMesher3D mesher(converter.getGeometryCollection(), topology, discretizationSettings,
                                        options.qualitySettings);
        meshAndReportDefects(mesher, figures);
        writeFigure(figures, "nodes", mesher.getMesh()->nodes.size());
        writeFigure(figures, "triangles", mesher.getMesh()->triangles.size());
        return;
    }

    Meshing::VolumeMesher3D mesher(converter.getGeometryCollection(), topology, discretizationSettings,
                                   options.qualitySettings);
    meshAndReportDefects(mesher, figures);
    auto& mesh = *mesher.getMesh();
    writeFigure(figures, "nodes", mesh.nodes.size());
    writeFigure(figures, "triangles", mesh.boundaryTriangles.size());
    writeFigure(figures, "tetrahedra", mesh.tetrahedra.size());
    reportTetrahedronQuality(mesh, figures);
}

/// The mesher keeps its defect report when it refuses a mesh after the audit,
/// so the defects are reported for such a refusal too.
template <typename Mesher>
void meshAndReportDefects(Mesher& mesher, std::ostream& figures)
{
    try
    {
        mesher.mesh();
    }
    catch (const OpenLoom::Exception&)
    {
        if (mesher.getBoundaryDefects()) reportDefects(*mesher.getBoundaryDefects(), figures);
        throw;
    }
    reportDefects(*mesher.getBoundaryDefects(), figures);
}

void reportDefects(const Meshing::BoundaryDefectReport3D& defectReport, std::ostream& figures)
{
    auto& defects = defectReport.defects;
    auto countKind = [&](Meshing::BoundaryDefectKind3D kind)
    { return std::ranges::count(defects, kind, &Meshing::BoundaryDefect3D::kind); };

    writeFigure(figures, "missing_face", countKind(Meshing::BoundaryDefectKind3D::MissingFace));
    writeFigure(figures, "excess_face", countKind(Meshing::BoundaryDefectKind3D::ExcessFace));
    writeFigure(figures, "surface_mismatch", countKind(Meshing::BoundaryDefectKind3D::SurfaceMismatch));
    writeFigure(figures, "folded_faces", countKind(Meshing::BoundaryDefectKind3D::FoldedFaces));
    writeFigure(figures, "below_minimum_feature_width",
                std::ranges::count(defects, true, &Meshing::BoundaryDefect3D::belowMinimumFeatureWidth));
    writeFigure(figures, "unmeshed_surfaces", defectReport.unmeshedSurfaceIds.size());
    writeFigure(figures, "narrow_surfaces", defectReport.narrowSurfaces.size());
}

void reportTetrahedronQuality(const Meshing::VolumeMesh3D& mesh, std::ostream& figures)
{
    // meshVolume() refuses a mesh without tetrahedra, so there is a worst one.
    auto worstFirst = Meshing::SliverFinder::find(mesh.tetrahedra, mesh.nodes, ANY_ANGLE_DEGREES);
    writeFigure(figures, "worst_dihedral_degrees", worstFirst.front().first);
    writeFigure(figures, "slivers_below_15",
                std::ranges::count_if(worstFirst, [](const auto& angleAndIndex)
                                      { return angleAndIndex.first < SLIVER_ANGLE_DEGREES; }));
}

template <typename Value>
void writeFigure(std::ostream& figures, const std::string& key, const Value& value)
{
    figures << key << '\t' << value << '\n'
            << std::flush;
}

std::string toOneCell(std::string text)
{
    std::ranges::replace_if(text, [](char character)
                            { return character == '\t' || character == '\n' || character == '\r'; }, ' ');
    return text;
}

} // namespace
