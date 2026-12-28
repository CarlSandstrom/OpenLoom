/**
 * @file MeshStepFileReport.cc
 * @brief Mesh one STEP file and write its figures to a report file.
 *
 * The C++ half of scripts/stress-test.py (OPE-291), which runs it once per file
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

constexpr int WRONG_USAGE = 2;
constexpr int REFUSED = 3;
constexpr int OUT_OF_MEMORY = 4;

constexpr const char* SURFACE_MODE = "surface";
constexpr const char* VOLUME_MODE = "volume";

constexpr double MAX_ANGLE_BETWEEN_SEGMENTS = std::numbers::pi / 8.0;

/// The same for every row of the table, whatever the mesher's settings are.
constexpr double SLIVER_ANGLE_DEGREES = 15.0;
/// Above every dihedral angle, so SliverFinder lists all tetrahedra.
constexpr double ANY_ANGLE_DEGREES = 360.0;

void meshAndReport(const std::string& mode,
                   const std::string& stepFile,
                   const MeshingOptions& options,
                   std::ostream& report);
template <typename Mesher>
void meshAndReportDefects(Mesher& mesher, std::ostream& report);
void reportDefects(const Meshing::BoundaryDefectReport3D& defectReport, std::ostream& report);
void reportWorstAngles(const Meshing::VolumeMesh3D& mesh, std::ostream& report);
template <typename Value>
void writeFigure(std::ostream& report, const std::string& key, const Value& value);
std::string toOneCell(std::string text);

} // namespace

int main(int argc, char* argv[])
{
    auto options = MeshingOptions::parse({argv + std::min(argc, 4), argv + argc});
    std::string mode = argc > 1 ? argv[1] : "";
    if (argc < 4 || !options || (mode != SURFACE_MODE && mode != VOLUME_MODE))
    {
        std::cerr << "Usage: " << argv[0] << " <" << SURFACE_MODE << "|" << VOLUME_MODE
                  << "> <step-file> <report-file> " << MeshingOptions::COMPOSITE_USAGE << " "
                  << MeshingOptions::QUALITY_USAGE << std::endl;
        return WRONG_USAGE;
    }
    std::ofstream report(argv[3]);
    if (!report)
    {
        std::cerr << "Cannot write the report file " << argv[3] << std::endl;
        return WRONG_USAGE;
    }

    Common::initializeLogging();

    // Any other exception escapes on purpose: it is not a refusal, and the
    // abort makes it a crash in the table.
    try
    {
        meshAndReport(mode, argv[2], *options, report);
    }
    catch (const OpenLoom::Exception& exception)
    {
        writeFigure(report, "message", toOneCell(exception.message()));
        return REFUSED;
    }
    catch (const std::bad_alloc&)
    {
        return OUT_OF_MEMORY;
    }
    catch (const Standard_OutOfMemory&)
    {
        return OUT_OF_MEMORY;
    }
    return 0;
}

namespace
{

void meshAndReport(const std::string& mode,
                   const std::string& stepFile,
                   const MeshingOptions& options,
                   std::ostream& report)
{
    Readers::StepReader3D reader(stepFile);
    TopTools_IndexedMapOfShape solids;
    TopExp::MapShapes(reader.getShape(), TopAbs_SOLID, solids);
    writeFigure(report, "solids", solids.Extent());

    Readers::TopoDS_ShapeConverter converter(reader.getShape());
    auto topology = Topology3D::CompositeTopologyBuilder::build(converter.getTopology(), options.composites);
    Geometry3D::DiscretizationSettings3D discretizationSettings(std::nullopt, MAX_ANGLE_BETWEEN_SEGMENTS);

    if (mode == SURFACE_MODE)
    {
        Meshing::SurfaceMesher3D mesher(converter.getGeometryCollection(), topology, discretizationSettings,
                                        options.qualitySettings);
        meshAndReportDefects(mesher, report);
        writeFigure(report, "nodes", mesher.getMesh()->nodes.size());
        writeFigure(report, "triangles", mesher.getMesh()->triangles.size());
        return;
    }

    Meshing::VolumeMesher3D mesher(converter.getGeometryCollection(), topology, discretizationSettings,
                                   options.qualitySettings);
    meshAndReportDefects(mesher, report);
    auto& mesh = *mesher.getMesh();
    writeFigure(report, "nodes", mesh.nodes.size());
    writeFigure(report, "triangles", mesh.boundaryTriangles.size());
    writeFigure(report, "tetrahedra", mesh.tetrahedra.size());
    reportWorstAngles(mesh, report);
}

/// The mesher keeps its defect report when it refuses a mesh after the audit,
/// so the defects are reported for such a refusal too.
template <typename Mesher>
void meshAndReportDefects(Mesher& mesher, std::ostream& report)
{
    try
    {
        mesher.mesh();
    }
    catch (const OpenLoom::Exception&)
    {
        if (mesher.getBoundaryDefects()) reportDefects(*mesher.getBoundaryDefects(), report);
        throw;
    }
    reportDefects(*mesher.getBoundaryDefects(), report);
}

void reportDefects(const Meshing::BoundaryDefectReport3D& defectReport, std::ostream& report)
{
    auto& defects = defectReport.defects;
    auto countKind = [&](Meshing::BoundaryDefectKind3D kind)
    { return std::ranges::count(defects, kind, &Meshing::BoundaryDefect3D::kind); };

    writeFigure(report, "missing_face", countKind(Meshing::BoundaryDefectKind3D::MissingFace));
    writeFigure(report, "excess_face", countKind(Meshing::BoundaryDefectKind3D::ExcessFace));
    writeFigure(report, "surface_mismatch", countKind(Meshing::BoundaryDefectKind3D::SurfaceMismatch));
    writeFigure(report, "folded_faces", countKind(Meshing::BoundaryDefectKind3D::FoldedFaces));
    writeFigure(report, "below_minimum_feature_width",
                std::ranges::count(defects, true, &Meshing::BoundaryDefect3D::belowMinimumFeatureWidth));
    writeFigure(report, "unmeshed_surfaces", defectReport.unmeshedSurfaceIds.size());
    writeFigure(report, "narrow_surfaces", defectReport.narrowSurfaces.size());
}

void reportWorstAngles(const Meshing::VolumeMesh3D& mesh, std::ostream& report)
{
    // meshVolume() refuses a mesh without tetrahedra, so there is a worst one.
    auto worstFirst = Meshing::SliverFinder::find(mesh.tetrahedra, mesh.nodes, ANY_ANGLE_DEGREES);
    writeFigure(report, "worst_dihedral_degrees", worstFirst.front().first);
    writeFigure(report, "slivers_below_15",
                Meshing::SliverFinder::find(mesh.tetrahedra, mesh.nodes, SLIVER_ANGLE_DEGREES).size());
}

template <typename Value>
void writeFigure(std::ostream& report, const std::string& key, const Value& value)
{
    report << key << '\t' << value << std::endl;
}

std::string toOneCell(std::string text)
{
    std::ranges::replace_if(text, [](char character)
                            { return character == '\t' || character == '\n' || character == '\r'; }, ' ');
    return text;
}

} // namespace
