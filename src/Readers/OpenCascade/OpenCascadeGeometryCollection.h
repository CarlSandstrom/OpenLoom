#pragma once

#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Vertex.hxx>
#include <map>
#include <optional>
#include <string>
#include <unordered_map>

namespace Readers
{

/// Finds a shape's id whatever the shape's orientation.
/// The hasher is also the equality, since std::equal_to would compare orientations.
using ShapeToIdMap = std::unordered_map<TopoDS_Shape, std::string, TopTools_ShapeMapHasher, TopTools_ShapeMapHasher>;

class OpenCascadeGeometryCollection
{
public:
    explicit OpenCascadeGeometryCollection(const TopoDS_Shape& shape);

    // Getters
    const std::map<std::string, TopoDS_Vertex>& getVertexMap() const;
    const std::map<std::string, TopoDS_Edge>& getEdgeMap() const;
    const std::map<std::string, TopoDS_Face>& getFaceMap() const;
    const std::map<std::string, TopoDS_Solid>& getSolidMap() const;

    // Methods for finding IDs of objects
    std::optional<std::string> findVertexId(const TopoDS_Vertex& vertex) const;
    std::optional<std::string> findEdgeId(const TopoDS_Edge& edge) const;
    std::optional<std::string> findSurfaceId(const TopoDS_Face& face) const;
    std::optional<std::string> findVolumeId(const TopoDS_Solid& solid) const;

private:
    void buildMaps();

private:
    const TopoDS_Shape& shape_;

    std::map<std::string, TopoDS_Vertex> vertexMap_;
    std::map<std::string, TopoDS_Edge> edgeMap_;
    std::map<std::string, TopoDS_Face> faceMap_;
    std::map<std::string, TopoDS_Solid> solidMap_;

    ShapeToIdMap vertexToIdMap_;
    ShapeToIdMap edgeToIdMap_;
    ShapeToIdMap faceToIdMap_;
    ShapeToIdMap solidToIdMap_;
};

} // namespace Readers