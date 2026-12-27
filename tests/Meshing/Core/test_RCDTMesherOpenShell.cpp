#include "Common/Exceptions/MeshException.h"
#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Meshing/Core/3D/RCDT/RCDTMesher.h"
#include "Readers/OpenCascade/TopoDS_ShapeConverter.h"
#include "Topology/Topology3D.h"

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepTools_ReShape.hxx>
#include <BRep_Builder.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax3.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>

#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include <gtest/gtest.h>

using namespace Meshing;

// ============================================================================
// RCDTMesherOpenShellTest
//
// meshVolume() refuses a CAD model without a closed shell before meshing
// starts, naming its open edges; meshSurface() still meshes it. A closed solid
// must not be refused for an edge that merely looks open. The unrefined sphere
// of RCDTMesherVolumeWithHoleInBoundaryTest covers seams and degenerate edges:
// it must get past this check to the boundary audit.
// ============================================================================

namespace
{

const Geometry3D::DiscretizationSettings3D DISCRETIZATION_SETTINGS(2, std::nullopt);

TopoDS_Shape makeBoxWithoutTop()
{
    BRepPrimAPI_MakeBox box(1.0, 1.0, 1.0);
    BRep_Builder builder;
    TopoDS_Shell shell;
    builder.MakeShell(shell);
    for (auto& face : {box.BottomFace(), box.FrontFace(), box.BackFace(), box.LeftFace(), box.RightFace()})
        builder.Add(shell, face);
    return shell;
}

TopoDS_Shape makeBoxBesideLooseFace()
{
    gp_Pln plane(gp_Pnt(3.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0));
    BRep_Builder builder;
    TopoDS_Compound compound;
    builder.MakeCompound(compound);
    builder.Add(compound, BRepPrimAPI_MakeBox(1.0, 1.0, 1.0).Shape());
    builder.Add(compound, BRepBuilderAPI_MakeFace(plane, 0.0, 1.0, 0.0, 1.0).Face());
    return compound;
}

TopoDS_Shape makeBoxWithLineInsideTop()
{
    BRepPrimAPI_MakeBox box(1.0, 1.0, 1.0);
    auto shape = box.Shape();
    auto top = box.TopFace();

    auto line = BRepBuilderAPI_MakeEdge(gp_Pnt(0.3, 0.5, 1.0), gp_Pnt(0.7, 0.5, 1.0)).Edge();
    line.Orientation(TopAbs_INTERNAL);

    BRep_Builder builder;
    TopoDS_Wire wire;
    builder.MakeWire(wire);
    builder.Add(wire, line);

    auto topWithLine = TopoDS::Face(top.EmptyCopied());
    for (TopoDS_Iterator iterator(top); iterator.More(); iterator.Next())
        builder.Add(topWithLine, iterator.Value());
    builder.Add(topWithLine, wire);

    BRepTools_ReShape replacer;
    replacer.Replace(top, topWithLine);
    return replacer.Apply(shape);
}

// The baffle is a free-standing face within the solid, stored as INTERNAL.
TopoDS_Shape makeBoxWithBaffle()
{
    gp_Pln plane(gp_Ax3(gp_Pnt(0.5, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0), gp_Dir(0.0, 1.0, 0.0)));
    auto baffle = BRepBuilderAPI_MakeFace(plane, 0.3, 0.7, 0.3, 0.7).Face();
    baffle.Orientation(TopAbs_INTERNAL);

    BRep_Builder builder;
    TopoDS_Shell shell;
    builder.MakeShell(shell);
    for (TopExp_Explorer explorer(BRepPrimAPI_MakeBox(1.0, 1.0, 1.0).Shape(), TopAbs_FACE); explorer.More(); explorer.Next())
        builder.Add(shell, explorer.Current());
    builder.Add(shell, baffle);

    TopoDS_Solid solid;
    builder.MakeSolid(solid);
    builder.Add(solid, shell);
    return solid;
}

double computeVolume(const VolumeMesh3D& mesh)
{
    double volume = 0.0;
    for (auto& tetrahedron : mesh.tetrahedra)
    {
        auto& origin = mesh.nodes[tetrahedron[0].value()];
        Vector3D first = mesh.nodes[tetrahedron[1].value()] - origin;
        Vector3D second = mesh.nodes[tetrahedron[2].value()] - origin;
        Vector3D third = mesh.nodes[tetrahedron[3].value()] - origin;
        volume += std::abs(first.cross(second).dot(third)) / 6.0;
    }
    return volume;
}

void expectMeshesUnitVolumeWithoutDefects(const TopoDS_Shape& shape)
{
    Readers::TopoDS_ShapeConverter converter(shape);
    RCDTMesher mesher(converter.getGeometryCollection(), converter.getTopology(), DISCRETIZATION_SETTINGS);

    mesher.meshVolume();

    EXPECT_NEAR(computeVolume(*mesher.getVolumeMesh()), 1.0, 1e-9);
    EXPECT_TRUE(mesher.getBoundaryDefects()->defects.empty());
}

} // namespace

TEST(RCDTMesherOpenShellTest, MeshVolumeThrowsNamingTheOpenEdges)
{
    Readers::TopoDS_ShapeConverter converter(makeBoxWithoutTop());
    std::vector<std::string> topEdgeIds;
    for (auto& edgeId : converter.getTopology().getAllEdgeIds())
    {
        auto edge = converter.getGeometryCollection().getEdge(edgeId);
        if (edge->getStartPoint().z() > 0.5 && edge->getEndPoint().z() > 0.5)
            topEdgeIds.push_back(edgeId);
    }
    ASSERT_EQ(topEdgeIds.size(), 4u);

    RCDTMesher mesher(converter.getGeometryCollection(), converter.getTopology(), DISCRETIZATION_SETTINGS);
    try
    {
        mesher.meshVolume();
        FAIL() << "An open shell was not refused";
    }
    catch (const OpenLoom::MeshException& exception)
    {
        EXPECT_EQ(exception.code(), OpenLoom::MeshException::ErrorCode::INVALID_TOPOLOGY);
        std::string message = exception.what();
        EXPECT_NE(message.find("4 edges"), std::string::npos) << message;
        for (auto& edgeId : topEdgeIds)
            EXPECT_NE(message.find(edgeId), std::string::npos) << edgeId << " missing from: " << message;
    }
    EXPECT_EQ(mesher.getVolumeMesh(), nullptr);
}

TEST(RCDTMesherOpenShellTest, MeshSurfaceIsAllowed)
{
    Readers::TopoDS_ShapeConverter converter(makeBoxWithoutTop());
    RCDTMesher mesher(converter.getGeometryCollection(), converter.getTopology(), DISCRETIZATION_SETTINGS);

    mesher.meshSurface();

    EXPECT_EQ(mesher.getSurfaceMesh()->faceTriangleIds.size(), 5u);
}

TEST(RCDTMesherOpenShellTest, ClosedBoxBesideALooseFaceIsMeshed)
{
    expectMeshesUnitVolumeWithoutDefects(makeBoxBesideLooseFace());
}

TEST(RCDTMesherOpenShellTest, ClosedBoxWithALineInsideAFaceIsMeshed)
{
    expectMeshesUnitVolumeWithoutDefects(makeBoxWithLineInsideTop());
}

TEST(RCDTMesherOpenShellTest, ClosedBoxWithABaffleIsMeshed)
{
    expectMeshesUnitVolumeWithoutDefects(makeBoxWithBaffle());
}
