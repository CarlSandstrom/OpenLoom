/**
 * @file ThinStripBoxSurface.cc
 * @brief Three boxes 10, 0.01 and 10 wide fused side by side: four narrow
 * strip faces lying flat between wide faces, meshed with and without merging
 * them into composites.
 *
 * Each box is 10 deep and 10 high. The fuse keeps the coplanar faces of
 * neighbouring boxes separate, so the middle box leaves strips 0.01 wide on
 * the top, bottom, front and back, each between two wide faces it continues
 * flat. The strips are narrower than the default minimum feature width.
 *
 * The first run turns compositeNarrowSurfaces off, so the strips are meshed
 * as they are and reported as narrow. The second, with the default settings,
 * merges each strip with its two neighbours into an automatic composite.
 *
 * Exports:
 *   - ThinStripBoxUnmergedSurface3D.vtu : strips meshed as modelled (color by SurfaceID)
 *   - ThinStripBoxSurface3D.vtu         : strips merged into automatic composites
 *   - and each as .nodes.tsv / .cells.tsv tables
 */

#include "Common/Logging.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"
#include "SurfaceMeshExample.h"
#include "Topology/Topology3D.h"
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Pnt.hxx>
#include <iostream>

int main()
{
    Common::initializeLogging();

    constexpr double BOX_WIDTH = 10.0;
    constexpr double STRIP_WIDTH = 0.01;
    constexpr double DEPTH = 10.0;
    constexpr double HEIGHT = 10.0;

    TopoDS_Shape left = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(BOX_WIDTH, DEPTH, HEIGHT)).Shape();
    TopoDS_Shape strip =
        BRepPrimAPI_MakeBox(gp_Pnt(BOX_WIDTH, 0.0, 0.0), gp_Pnt(BOX_WIDTH + STRIP_WIDTH, DEPTH, HEIGHT)).Shape();
    TopoDS_Shape right = BRepPrimAPI_MakeBox(gp_Pnt(BOX_WIDTH + STRIP_WIDTH, 0.0, 0.0),
                                             gp_Pnt(2.0 * BOX_WIDTH + STRIP_WIDTH, DEPTH, HEIGHT))
                             .Shape();
    TopoDS_Shape shape = BRepAlgoAPI_Fuse(BRepAlgoAPI_Fuse(left, strip).Shape(), right).Shape();

    Readers::TopoDS_ShapeConverter converter(shape);
    std::cout << "Faces: " << converter.getTopology().getAllSurfaceIds().size() << "\n";

    Meshing::SurfaceMesh3DQualitySettings unmerged;
    unmerged.compositeNarrowSurfaces = false;
    std::cout << "\n== Narrow surfaces left as modelled\n";
    SurfaceMeshExample::meshAndExport(converter.getGeometryCollection(), converter.getTopology(), unmerged,
                                      "ThinStripBoxUnmergedSurface");

    std::cout << "\n== Narrow surfaces merged into automatic composites (default)\n";
    SurfaceMeshExample::meshAndExport(converter.getGeometryCollection(), converter.getTopology(),
                                      Meshing::SurfaceMesh3DQualitySettings{}, "ThinStripBoxSurface");

    return 0;
}
