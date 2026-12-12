/**
 * @file ThinStripBoxSurface.cc
 * @brief Three boxes 10, 0.01 and 10 wide fused side by side: four narrow
 * strip faces lying flat between wide faces.
 *
 * Each box is 10 deep and 10 high. The fuse keeps the coplanar faces of
 * neighbouring boxes separate, so the middle box leaves strips 0.01 wide on
 * the top, bottom, front and back, each between two wide faces it continues
 * flat: the shape of face_52 between face_83 and face_84 on
 * Flanged_Housing.step (OPE-257). The strips are narrower than the default
 * minimum feature width, so they are reported as narrow surfaces.
 *
 * Exports:
 *   - ThinStripBoxSurface3D.vtu : surface mesh (color by SurfaceID)
 *   - ThinStripBoxSurface.nodes.tsv, ThinStripBoxSurface.cells.tsv : the same mesh as tables
 */

#include "BoundaryDefectPrinter.h"
#include "Common/Logging.h"
#include "Export/TsvExporter.h"
#include "Export/VtkExporter.h"
#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Meshing/Core/3D/Surface/SurfaceMesher3D.h"
#include "Meshing/Data/3D/BoundaryDefectReport3D.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Pnt.hxx>
#include <iostream>
#include <numbers>

int main()
{
    Common::initializeLogging();

    constexpr double WIDE = 10.0;
    constexpr double STRIP_WIDTH = 0.01;
    constexpr double DEPTH = 10.0;
    constexpr double HEIGHT = 10.0;

    TopoDS_Shape left = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(WIDE, DEPTH, HEIGHT)).Shape();
    TopoDS_Shape strip =
        BRepPrimAPI_MakeBox(gp_Pnt(WIDE, 0.0, 0.0), gp_Pnt(WIDE + STRIP_WIDTH, DEPTH, HEIGHT)).Shape();
    TopoDS_Shape right =
        BRepPrimAPI_MakeBox(gp_Pnt(WIDE + STRIP_WIDTH, 0.0, 0.0), gp_Pnt(2.0 * WIDE + STRIP_WIDTH, DEPTH, HEIGHT))
            .Shape();
    TopoDS_Shape shape = BRepAlgoAPI_Fuse(BRepAlgoAPI_Fuse(left, strip).Shape(), right).Shape();

    Readers::TopoDS_ShapeConverter converter(shape);
    std::cout << "Faces: " << converter.getTopology().getAllSurfaceIds().size() << "\n";

    Geometry3D::DiscretizationSettings3D settings(std::nullopt, std::numbers::pi / 8.0, 2);
    Meshing::SurfaceMesher3D mesher(converter.getGeometryCollection(),
                                    converter.getTopology(),
                                    settings,
                                    Meshing::SurfaceMesh3DQualitySettings{});
    mesher.mesh();
    auto& surfaceMesh = *mesher.getMesh();
    std::cout << "SurfaceMesh3D: " << surfaceMesh.nodes.size() << " nodes, " << surfaceMesh.triangles.size()
              << " triangles, " << surfaceMesh.faceTriangleIds.size() << " faces\n";
    std::cout << "Boundary defects: " << mesher.getBoundaryDefects()->defects.size() << "\n";
    BoundaryDefectPrinter::printNarrowSurfaces(std::cout, *mesher.getBoundaryDefects());

    Export::VtkExporter exporter;
    exporter.writeSurfaceMesh(surfaceMesh, "ThinStripBoxSurface3D.vtu");
    std::cout << "Exported surface mesh to ThinStripBoxSurface3D.vtu (color by SurfaceID)\n";
    Export::TsvExporter::writeSurfaceMesh(surfaceMesh, "ThinStripBoxSurface");

    return 0;
}
