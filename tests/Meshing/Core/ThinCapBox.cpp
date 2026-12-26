#include "ThinCapBox.h"

#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Meshing/Core/3D/General/ElementGeometry3D.h"
#include "Meshing/Core/3D/Volume/VolumeMesher3D.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <numbers>
#include <optional>

namespace TestSupport
{

// Mirrors the shape in src/Examples/3D/Volume/ThinCapBoxVolume.cc.
Meshing::VolumeMesh3D meshThinCapBox(const Meshing::SurfaceMesh3DQualitySettings& quality)
{
    TopoDS_Shape box = BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shape();
    TopoDS_Shape pocket = BRepPrimAPI_MakeBox(gp_Pnt(2.0, 2.0, 0.0), 6.0, 6.0, 9.0).Shape();
    Readers::TopoDS_ShapeConverter converter(BRepAlgoAPI_Cut(box, pocket).Shape());

    Meshing::VolumeMesher3D mesher(converter.getGeometryCollection(), converter.getTopology(),
                                   Geometry3D::DiscretizationSettings3D(std::nullopt, std::numbers::pi / 8.0), quality);
    mesher.mesh();
    return *mesher.getMesh();
}

double worstDihedralAngle(const Meshing::VolumeMesh3D& mesh)
{
    auto worst = 180.0;
    for (auto& tetrahedron : mesh.tetrahedra)
        worst = std::min(worst, Meshing::ElementGeometry3D::computeMinimumDihedralAngle(tetrahedron, mesh.nodes));
    return worst;
}

} // namespace TestSupport
