/**
 * @file ZFoldSurface.cc
 * @brief Smallest reproduction of clip-4's face_17: a strip folded between two
 * parallel faces 0.004 apart, narrower than the minimum feature width.
 *
 * The protecting balls on the fold curves are held at the minimum size by the
 * parallel face they share no corner with, so the mesh irons the Z into a
 * step. Every defect has a node on such a ball, so all are flagged as below
 * the minimum feature width.
 *
 * Exports:
 *   - ZFoldSurface3D.vtu : surface mesh (color by SurfaceID)
 *   - ZFoldSurface.nodes.tsv, ZFoldSurface.cells.tsv : the same mesh as tables
 */

#include "Common/Logging.h"
#include "ExampleShapes3D.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"
#include "SurfaceMeshExample.h"

int main()
{
    Common::initializeLogging();

    Readers::TopoDS_ShapeConverter converter(ExampleShapes3D::buildZFoldPrism());

    Meshing::SurfaceMesh3DQualitySettings qualitySettings;
    qualitySettings.minimumFeatureWidth = ExampleShapes3D::Z_FOLD_MINIMUM_FEATURE_WIDTH;
    SurfaceMeshExample::meshAndExport(converter.getGeometryCollection(), converter.getTopology(), qualitySettings,
                                      "ZFoldSurface");

    return 0;
}
