#include "OpenCascadeGeometryCollection.h"
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>

using namespace Readers;

namespace
{
template <typename Shape>
ShapeToIdMap invert(const std::map<std::string, Shape>& shapeMap);
std::optional<std::string> findId(const ShapeToIdMap& shapeToIdMap, const TopoDS_Shape& shape);
} // namespace

OpenCascadeGeometryCollection::OpenCascadeGeometryCollection(const TopoDS_Shape& shape) :
    shape_(shape)
{
    buildMaps();
}

const std::map<std::string, TopoDS_Vertex>& OpenCascadeGeometryCollection::getVertexMap() const
{
    return vertexMap_;
}

const std::map<std::string, TopoDS_Edge>& OpenCascadeGeometryCollection::getEdgeMap() const
{
    return edgeMap_;
}

const std::map<std::string, TopoDS_Face>& OpenCascadeGeometryCollection::getFaceMap() const
{
    return faceMap_;
}

const std::map<std::string, TopoDS_Solid>& OpenCascadeGeometryCollection::getSolidMap() const
{
    return solidMap_;
}

std::optional<std::string> OpenCascadeGeometryCollection::findVertexId(const TopoDS_Vertex& vertex) const
{
    return findId(vertexToIdMap_, vertex);
}

std::optional<std::string> OpenCascadeGeometryCollection::findEdgeId(const TopoDS_Edge& edge) const
{
    return findId(edgeToIdMap_, edge);
}

std::optional<std::string> OpenCascadeGeometryCollection::findSurfaceId(const TopoDS_Face& face) const
{
    return findId(faceToIdMap_, face);
}

std::optional<std::string> OpenCascadeGeometryCollection::findVolumeId(const TopoDS_Solid& solid) const
{
    return findId(solidToIdMap_, solid);
}

void OpenCascadeGeometryCollection::buildMaps()
{
    // Build face map
    TopExp_Explorer faceExplorer(shape_, TopAbs_FACE);
    size_t faceCount = 0;
    while (faceExplorer.More())
    {
        TopoDS_Face face = TopoDS::Face(faceExplorer.Current());
        std::string faceId = "face_" + std::to_string(faceCount);
        faceMap_[faceId] = face;
        faceExplorer.Next();
        faceCount++;
    }

    // Build edge map
    TopTools_IndexedMapOfShape edgeMap;
    TopExp::MapShapes(shape_, TopAbs_EDGE, edgeMap);

    for (int i = 1; i <= edgeMap.Extent(); i++)
    {
        TopoDS_Edge edge = TopoDS::Edge(edgeMap.FindKey(i));
        std::string edgeId = "edge_" + std::to_string(i - 1);
        edgeMap_[edgeId] = edge;
    }

    // Build vertex map
    TopTools_IndexedMapOfShape vertexMap;
    TopExp::MapShapes(shape_, TopAbs_VERTEX, vertexMap);

    for (int i = 1; i <= vertexMap.Extent(); i++)
    {
        TopoDS_Vertex vertex = TopoDS::Vertex(vertexMap.FindKey(i));
        std::string vertexId = "vertex_" + std::to_string(i - 1);
        vertexMap_[vertexId] = vertex;
    }

    // Build solid map
    TopExp_Explorer solidExplorer(shape_, TopAbs_SOLID);
    size_t solidCount = 0;
    while (solidExplorer.More())
    {
        TopoDS_Solid solid = TopoDS::Solid(solidExplorer.Current());
        std::string solidId = "solid_" + std::to_string(solidCount);
        solidMap_[solidId] = solid;
        solidExplorer.Next();
        solidCount++;
    }

    vertexToIdMap_ = invert(vertexMap_);
    edgeToIdMap_ = invert(edgeMap_);
    faceToIdMap_ = invert(faceMap_);
    solidToIdMap_ = invert(solidMap_);
}

namespace
{

template <typename Shape>
ShapeToIdMap invert(const std::map<std::string, Shape>& shapeMap)
{
    ShapeToIdMap shapeToIdMap;
    // A face or solid shared by several parents is listed once for each; emplace
    // keeps the first of its ids in the map's alphabetical order.
    for (const auto& [id, shape] : shapeMap)
        shapeToIdMap.emplace(shape, id);
    return shapeToIdMap;
}

std::optional<std::string> findId(const ShapeToIdMap& shapeToIdMap, const TopoDS_Shape& shape)
{
    auto iterator = shapeToIdMap.find(shape);
    if (iterator == shapeToIdMap.end()) return std::nullopt;
    return iterator->second;
}

} // namespace
