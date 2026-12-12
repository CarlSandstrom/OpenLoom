/**
 * @file SteppedCylinderSurfaceMesh.cc
 * @brief Two coaxial cylinders of nearly equal radius fused at their flat ends,
 * meshed once as they are and once with a composite surface.
 *
 * Radius 10.0 and 10.2, each 10 long along z; the second radius and the length
 * can be given as arguments, and the minimum feature width as an option:
 * SteppedCylinderSurfaceMesh [radius1] [length] [--minimum-feature-width <width>].
 * The fuse leaves an annular step face radius1 - 10 wide where they meet: a
 * thin strip next to two large faces, the shape of the narrow faces on the
 * bore of Flanged_Housing.step (OPE-257, OPE-259), isolated from the rest of
 * that part.
 *
 * The smallest protecting ball is 1e-3 of the bounding-box diagonal (about
 * 0.035 at the defaults). A step narrower than that cannot be resolved: the
 * balls on its two circles are floored at a size that spans it, and the mesh
 * leaves faces missing there (try radius1 = 10.02), and the step is reported
 * as a narrow surface.
 *
 * The second run merges the step into the radius1 cylinder's side as one
 * composite surface (OPE-259). The circle between them is then internal to
 * the composite and gets no protecting balls, so nothing narrower than the
 * floor is left to protect.
 *
 * Exports:
 *   - SteppedCylinderSurfaceMesh3D.vtu          : as modelled (color by SurfaceID)
 *   - SteppedCylinderCompositeSurfaceMesh3D.vtu : step merged into the side
 */

#include "BoundaryDefectPrinter.h"
#include "Common/Logging.h"
#include "Export/TsvExporter.h"
#include "Export/VtkExporter.h"
#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Geometry/3D/Base/ISurface3D.h"
#include "Meshing/Core/3D/Surface/SurfaceMesher3D.h"
#include "Meshing/Data/3D/BoundaryDefectReport3D.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "MeshingOptions.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"
#include "Topology/CompositeTopologyBuilder.h"
#include "Topology/Topology3D.h"
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <TopoDS_Shape.hxx>
#include <algorithm>
#include <cmath>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <iostream>
#include <numbers>
#include <string>
#include <string_view>

namespace
{
std::string surfaceIdAtHeight(const Readers::TopoDS_ShapeConverter& converter, double z);
void meshAndExport(const Readers::TopoDS_ShapeConverter& converter,
                   const Topology3D::Topology3D& topology,
                   const Meshing::SurfaceMesh3DQualitySettings& qualitySettings,
                   const std::string& name);
} // namespace

int main(int argc, char* argv[])
{
    // The program name, then up to two positional arguments before the options.
    constexpr int MAXIMUM_LEADING_ARGUMENTS = 3;
    auto positionalCount = 1;
    while (positionalCount < std::min(argc, MAXIMUM_LEADING_ARGUMENTS) &&
           !std::string_view(argv[positionalCount]).starts_with("--"))
        ++positionalCount;
    auto options = MeshingOptions::parse({argv + positionalCount, argv + argc});
    if (!options || !options->composites.empty())
    {
        std::cerr << "Usage: " << argv[0] << " [radius1] [length] [--minimum-feature-width <width>]" << std::endl;
        return 1;
    }

    Common::initializeLogging();

    constexpr double RADIUS_0 = 10.0;
    auto radius1 = positionalCount > 1 ? std::stod(argv[1]) : 10.2;
    auto length = positionalCount > 2 ? std::stod(argv[2]) : 10.0;
    Meshing::SurfaceMesh3DQualitySettings qualitySettings;
    qualitySettings.minimumFeatureWidth = options->minimumFeatureWidth;

    gp_Dir axisZ(0.0, 0.0, 1.0);
    TopoDS_Shape cylinder0 = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), axisZ), RADIUS_0, length).Shape();
    TopoDS_Shape cylinder1 =
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, length), axisZ), radius1, length).Shape();
    TopoDS_Shape shape = BRepAlgoAPI_Fuse(cylinder0, cylinder1).Shape();

    Readers::TopoDS_ShapeConverter converter(shape);
    std::cout << "Faces: " << converter.getTopology().getAllSurfaceIds().size() << "\n";

    std::cout << "\n== As modelled\n";
    meshAndExport(converter, converter.getTopology(), qualitySettings, "SteppedCylinderSurfaceMesh");

    auto stepId = surfaceIdAtHeight(converter, length);
    auto sideId = surfaceIdAtHeight(converter, 1.5 * length);
    std::cout << "\n== Composite: step " << stepId << " merged into side " << sideId << "\n";
    auto compositeTopology =
        Topology3D::CompositeTopologyBuilder::build(converter.getTopology(), {{"stepped_side", {stepId, sideId}}});
    meshAndExport(converter, compositeTopology, qualitySettings, "SteppedCylinderCompositeSurfaceMesh");

    return 0;
}

namespace
{

/// The face whose parameter-domain midpoint lies at height @p z: the step at
/// the joint, or a cylinder side at its middle.
std::string surfaceIdAtHeight(const Readers::TopoDS_ShapeConverter& converter, double z)
{
    for (auto& surfaceId : converter.getTopology().getAllSurfaceIds())
    {
        auto surface = converter.getGeometryCollection().getSurface(surfaceId);
        auto bounds = surface->getParameterBounds();
        auto midpoint = surface->getPoint(0.5 * (bounds.getUMin() + bounds.getUMax()),
                                          0.5 * (bounds.getVMin() + bounds.getVMax()));
        if (std::abs(midpoint.z() - z) < 1e-9) return surfaceId;
    }
    return {};
}

void meshAndExport(const Readers::TopoDS_ShapeConverter& converter,
                   const Topology3D::Topology3D& topology,
                   const Meshing::SurfaceMesh3DQualitySettings& qualitySettings,
                   const std::string& name)
{
    Geometry3D::DiscretizationSettings3D settings(std::nullopt, std::numbers::pi / 8.0, 2);
    Meshing::SurfaceMesher3D mesher(converter.getGeometryCollection(),
                                    topology,
                                    settings,
                                    qualitySettings);
    mesher.mesh();
    auto& surfaceMesh = *mesher.getMesh();
    std::cout << "SurfaceMesh3D: " << surfaceMesh.nodes.size() << " nodes, " << surfaceMesh.triangles.size()
              << " triangles, " << surfaceMesh.faceTriangleIds.size() << " faces\n";
    std::cout << "Boundary defects: " << mesher.getBoundaryDefects()->defects.size() << "\n";
    BoundaryDefectPrinter::printNarrowSurfaces(std::cout, *mesher.getBoundaryDefects());
    BoundaryDefectPrinter::printAutomaticComposites(std::cout, *mesher.getBoundaryDefects());

    Export::VtkExporter exporter;
    exporter.writeSurfaceMesh(surfaceMesh, name + "3D.vtu");
    std::cout << "Exported surface mesh to " << name << "3D.vtu (color by SurfaceID)\n";
    Export::TsvExporter::writeSurfaceMesh(surfaceMesh, name);
}

} // namespace
