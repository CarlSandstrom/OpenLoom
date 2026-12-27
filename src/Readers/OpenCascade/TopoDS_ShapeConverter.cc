#include "TopoDS_ShapeConverter.h"
#include "../../Geometry/3D/Base/ICorner3D.h"
#include "../../Geometry/3D/Base/IEdge3D.h"
#include "../../Geometry/3D/Base/ISurface3D.h"
#include "../../Geometry/3D/Base/IVolume3D.h"
#include "../../Geometry/3D/OpenCascade/OpenCascadeCorner.h"
#include "../../Geometry/3D/OpenCascade/OpenCascadeEdge.h"
#include "../../Geometry/3D/OpenCascade/OpenCascadeSurface.h"
#include "../../Geometry/3D/OpenCascade/OpenCascadeVolume.h"
#include <BRepBndLib.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <Bnd_Box.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <optional>
#include <set>
using namespace Readers;

namespace
{
Eigen::AlignedBox3d computeBoundingBox(const TopoDS_Shape& shape);
bool liesInsideFace(const TopoDS_Edge& edge, const TopoDS_Face& face);
} // namespace

TopoDS_ShapeConverter::TopoDS_ShapeConverter(const TopoDS_Shape& shape) :
    shape_(shape),
    openCascadeGeometryCollection_(std::make_unique<OpenCascadeGeometryCollection>(shape))
{
    buildTopology();
    buildGeometryCollection();
}

const Topology3D::Topology3D& TopoDS_ShapeConverter::getTopology() const
{
    return *topology_;
}

const Geometry3D::GeometryCollection3D& TopoDS_ShapeConverter::getGeometryCollection() const
{
    return *geometryCollection_;
}

void TopoDS_ShapeConverter::buildTopology()
{
    createSurfaces();
    createEdges();
    createCorners();
    createVolumes();

    topology_ = std::make_unique<Topology3D::Topology3D>(std::unordered_map<std::string, Topology3D::Surface3D>(surfaces_),
                                                         std::unordered_map<std::string, Topology3D::Edge3D>(edges_),
                                                         std::unordered_map<std::string, Topology3D::Corner3D>(corners_),
                                                         std::move(seams_),
                                                         Topology3D::CompositeSurfaceCollection{},
                                                         std::unordered_map<std::string, Topology3D::Volume3D>(volumes_));
}

void TopoDS_ShapeConverter::buildGeometryCollection()
{
    auto vertexMap = openCascadeGeometryCollection_->getVertexMap();
    auto edgeMap = openCascadeGeometryCollection_->getEdgeMap();
    auto faceMap = openCascadeGeometryCollection_->getFaceMap();
    auto solidMap = openCascadeGeometryCollection_->getSolidMap();

    std::unordered_map<std::string, std::unique_ptr<Geometry3D::ISurface3D>> surfaces;
    std::unordered_map<std::string, std::unique_ptr<Geometry3D::IEdge3D>> edges;
    std::unordered_map<std::string, std::unique_ptr<Geometry3D::ICorner3D>> corners;
    std::unordered_map<std::string, std::unique_ptr<Geometry3D::IVolume3D>> volumes;

    for (const auto& [id, vertex] : vertexMap)
    {
        std::unique_ptr<Geometry3D::OpenCascadeCorner> corner = std::make_unique<Geometry3D::OpenCascadeCorner>(vertex);
        corners.emplace(id, std::move(corner));
    }

    for (const auto& [id, edge] : edgeMap)
    {
        std::unique_ptr<Geometry3D::OpenCascadeEdge> edgePointer = std::make_unique<Geometry3D::OpenCascadeEdge>(edge);
        edges.emplace(id, std::move(edgePointer));
    }

    for (const auto& [id, face] : faceMap)
    {
        std::unique_ptr<Geometry3D::OpenCascadeSurface> surface = std::make_unique<Geometry3D::OpenCascadeSurface>(face);
        surfaces.emplace(id, std::move(surface));
    }

    for (const auto& [id, solid] : solidMap)
    {
        std::unique_ptr<Geometry3D::OpenCascadeVolume> volume = std::make_unique<Geometry3D::OpenCascadeVolume>(solid);
        volumes.emplace(id, std::move(volume));
    }

    geometryCollection_ = std::make_unique<Geometry3D::GeometryCollection3D>(std::move(surfaces),
                                                                             std::move(edges),
                                                                             std::move(corners),
                                                                             computeBoundingBox(shape_),
                                                                             std::move(volumes));
}

void TopoDS_ShapeConverter::createSurfaces()
{
    const auto& faceMap = openCascadeGeometryCollection_->getFaceMap();

    // Map edges to their adjacent faces. This is used for finding adjacent surfaces.
    TopTools_IndexedDataMapOfShapeListOfShape edgeToFacesMap;
    TopExp::MapShapesAndAncestors(shape_, TopAbs_EDGE, TopAbs_FACE, edgeToFacesMap);

    for (auto& [id, face] : faceMap)
    {
        std::vector<std::string> boundaryEdgeIds;
        std::vector<std::string> cornerIds;
        std::vector<std::string> adjacentSurfaceIds;

        // Find all edges of the face, preserving seam edge occurrences.
        // BRepTools_WireExplorer visits seam edges twice (once in each direction),
        // which is required to correctly close the UV domain of cylindrical/toroidal faces.
        std::set<std::string> seenEdgeIds;
        for (TopExp_Explorer wireExplorer(face, TopAbs_WIRE); wireExplorer.More(); wireExplorer.Next())
        {
            const TopoDS_Wire& wire = TopoDS::Wire(wireExplorer.Current());
            BRepTools_WireExplorer edgeExplorer(wire, face);
            for (; edgeExplorer.More(); edgeExplorer.Next())
            {
                const TopoDS_Edge& edge = edgeExplorer.Current();
                auto optionalEdgeId = openCascadeGeometryCollection_->findEdgeId(edge);
                if (!optionalEdgeId.has_value())
                    continue;
                const std::string& edgeId = optionalEdgeId.value();
                if (seenEdgeIds.count(edgeId) == 0)
                {
                    boundaryEdgeIds.push_back(edgeId);
                    seenEdgeIds.insert(edgeId);
                }
                else
                {
                    // Second occurrence: seam edge traversed in reverse — add as twin
                    boundaryEdgeIds.push_back(edgeId + "_seam");
                }
            }
        }

        // Find all vertices of the face
        TopTools_IndexedMapOfShape vertexMap;
        TopExp::MapShapes(face, TopAbs_VERTEX, vertexMap);

        for (size_t i = 1; i <= vertexMap.Extent(); ++i)
        {
            const TopoDS_Vertex& vertex = TopoDS::Vertex(vertexMap(i));
            auto vertexId = openCascadeGeometryCollection_->findVertexId(vertex);
            if (vertexId.has_value())
            {
                cornerIds.push_back(vertexId.value());
            }
        }

        // Find all adjacent surfaces of the face
        TopTools_IndexedMapOfShape edgesOfFace;
        TopExp::MapShapes(face, TopAbs_EDGE, edgesOfFace);
        for (int i = 1; i <= edgesOfFace.Extent(); ++i)
        {
            const TopoDS_Edge& edge = TopoDS::Edge(edgesOfFace(i));

            if (edgeToFacesMap.Contains(edge))
            {
                const TopTools_ListOfShape& facesOnEdge = edgeToFacesMap.FindFromKey(edge);

                // Add all faces except the current one
                for (TopTools_ListIteratorOfListOfShape it(facesOnEdge); it.More(); it.Next())
                {
                    const TopoDS_Face& adjacentFace = TopoDS::Face(it.Value());

                    // Skip the current face itself
                    if (!adjacentFace.IsSame(face))
                    {
                        auto adjacentFaceId = openCascadeGeometryCollection_->findSurfaceId(adjacentFace);
                        if (adjacentFaceId.has_value())
                        {
                            adjacentSurfaceIds.push_back(adjacentFaceId.value());
                        }
                    }
                }
            }
        }

        surfaces_.emplace(id, Topology3D::Surface3D(id, boundaryEdgeIds, cornerIds, adjacentSurfaceIds, {}));
    }
}

void TopoDS_ShapeConverter::createEdges()
{
    for (auto& [id, edge] : openCascadeGeometryCollection_->getEdgeMap())
    {
        // Get start and end vertices
        TopoDS_Vertex startVertex, endVertex;
        TopExp::Vertices(edge, startVertex, endVertex);

        auto optionalStartCornerId = openCascadeGeometryCollection_->findVertexId(startVertex);
        auto optionalEndCornerId = openCascadeGeometryCollection_->findVertexId(endVertex);

        std::string startCornerId = optionalStartCornerId.has_value() ? optionalStartCornerId.value() : "";
        std::string endCornerId = optionalEndCornerId.has_value() ? optionalEndCornerId.value() : "";

        // Find adjacent surfaces
        std::vector<std::string> adjacentSurfaceIds;
        TopTools_IndexedDataMapOfShapeListOfShape edgeToFacesMap;
        TopExp::MapShapesAndAncestors(shape_, TopAbs_EDGE, TopAbs_FACE, edgeToFacesMap);

        if (edgeToFacesMap.Contains(edge))
        {
            const TopTools_ListOfShape& facesOnEdge = edgeToFacesMap.FindFromKey(edge);
            for (TopTools_ListIteratorOfListOfShape it(facesOnEdge); it.More(); it.Next())
            {
                const TopoDS_Face& face = TopoDS::Face(it.Value());
                auto optionalFaceId = openCascadeGeometryCollection_->findSurfaceId(face);
                if (optionalFaceId.has_value())
                {
                    adjacentSurfaceIds.push_back(optionalFaceId.value());
                    // The face lies on both sides, but OpenCASCADE lists it once
                    if (liesInsideFace(edge, face))
                        adjacentSurfaceIds.push_back(optionalFaceId.value());
                }
            }
        }

        edges_.emplace(id, Topology3D::Edge3D(id, startCornerId, endCornerId, adjacentSurfaceIds));
    }

    // Create synthetic seam twin edges for any "_seam" boundary entries in surfaces_.
    // A seam twin is the same physical edge traversed in reverse to close the UV domain.
    // Each twin uses edge-specific corner IDs ("<twinId>_start" / "<twinId>_end") so that
    // doubly-periodic surfaces (torus) — where multiple twins share the same 3D vertex —
    // get distinct corners.
    for (const auto& [surfaceId, surface] : surfaces_)
    {
        for (const auto& edgeId : surface.getBoundaryEdgeIds())
        {
            if (!edgeId.ends_with("_seam"))
                continue;
            if (edges_.count(edgeId) > 0)
                continue;

            std::string originalId = edgeId.substr(0, edgeId.size() - 5);
            auto originalIterator = edges_.find(originalId);
            if (originalIterator == edges_.end())
                continue;

            const auto& original = originalIterator->second;

            // Each twin gets unique corner IDs so that doubly-periodic surfaces with a
            // single shared 3D vertex (torus) produce distinct UV corners per twin.
            edges_.emplace(edgeId,
                           Topology3D::Edge3D(edgeId,
                                              edgeId + "_start",
                                              edgeId + "_end",
                                              original.getAdjacentSurfaceIds()));
            seams_.addPair(originalId, edgeId);
        }
    }
}

void TopoDS_ShapeConverter::createCorners()
{
    for (auto& [id, vertex] : openCascadeGeometryCollection_->getVertexMap())
    {
        // Find connected edges
        std::set<std::string> connectedEdgeIds;
        TopTools_IndexedDataMapOfShapeListOfShape vertexToEdgesMap;
        TopExp::MapShapesAndAncestors(shape_, TopAbs_VERTEX, TopAbs_EDGE, vertexToEdgesMap);

        if (vertexToEdgesMap.Contains(vertex))
        {
            const TopTools_ListOfShape& edgesOnVertex = vertexToEdgesMap.FindFromKey(vertex);
            for (TopTools_ListIteratorOfListOfShape it(edgesOnVertex); it.More(); it.Next())
            {
                const TopoDS_Edge& edge = TopoDS::Edge(it.Value());
                auto optionalEdgeId = openCascadeGeometryCollection_->findEdgeId(edge);
                if (optionalEdgeId.has_value())
                {
                    connectedEdgeIds.insert(optionalEdgeId.value());
                }
            }
        }

        // Find connected surfaces
        std::set<std::string> connectedSurfaceIds;
        TopTools_IndexedDataMapOfShapeListOfShape vertexToFacesMap;
        TopExp::MapShapesAndAncestors(shape_, TopAbs_VERTEX, TopAbs_FACE, vertexToFacesMap);

        if (vertexToFacesMap.Contains(vertex))
        {
            const TopTools_ListOfShape& facesOnVertex = vertexToFacesMap.FindFromKey(vertex);
            for (TopTools_ListIteratorOfListOfShape it(facesOnVertex); it.More(); it.Next())
            {
                const TopoDS_Face& face = TopoDS::Face(it.Value());
                auto optionalFaceId = openCascadeGeometryCollection_->findSurfaceId(face);
                if (optionalFaceId.has_value())
                {
                    connectedSurfaceIds.insert(optionalFaceId.value());
                }
            }
        }

        corners_.emplace(id, Topology3D::Corner3D(id, connectedEdgeIds, connectedSurfaceIds));
    }
}

void TopoDS_ShapeConverter::createVolumes()
{
    const auto& solidMap = openCascadeGeometryCollection_->getSolidMap();

    // Map faces to their adjacent solids. This is used for finding adjacent
    // volumes -- two solids sharing a boundary face are adjacent phases.
    TopTools_IndexedDataMapOfShapeListOfShape faceToSolidsMap;
    TopExp::MapShapesAndAncestors(shape_, TopAbs_FACE, TopAbs_SOLID, faceToSolidsMap);

    for (const auto& [id, solid] : solidMap)
    {
        std::vector<std::string> boundarySurfaceIds;
        std::set<std::string> adjacentVolumeIds;

        TopTools_IndexedMapOfShape facesOfSolid;
        TopExp::MapShapes(solid, TopAbs_FACE, facesOfSolid);

        for (int i = 1; i <= facesOfSolid.Extent(); ++i)
        {
            const TopoDS_Face& face = TopoDS::Face(facesOfSolid(i));
            auto optionalFaceId = openCascadeGeometryCollection_->findSurfaceId(face);
            if (optionalFaceId.has_value())
            {
                boundarySurfaceIds.push_back(optionalFaceId.value());
            }

            if (!faceToSolidsMap.Contains(face))
                continue;

            const TopTools_ListOfShape& solidsOnFace = faceToSolidsMap.FindFromKey(face);
            for (TopTools_ListIteratorOfListOfShape it(solidsOnFace); it.More(); it.Next())
            {
                const TopoDS_Solid& adjacentSolid = TopoDS::Solid(it.Value());

                // Skip the current solid itself
                if (!adjacentSolid.IsSame(solid))
                {
                    auto adjacentSolidId = openCascadeGeometryCollection_->findVolumeId(adjacentSolid);
                    if (adjacentSolidId.has_value())
                    {
                        adjacentVolumeIds.insert(adjacentSolidId.value());
                    }
                }
            }
        }

        volumes_.emplace(id,
                         Topology3D::Volume3D(id,
                                              boundarySurfaceIds,
                                              std::vector<std::string>(adjacentVolumeIds.begin(),
                                                                        adjacentVolumeIds.end())));
    }
}

namespace
{

/// True for an edge imprinted on the face rather than bounding it.
bool liesInsideFace(const TopoDS_Edge& edge, const TopoDS_Face& face)
{
    // The explorer combines the face's orientation into its edges', so on a face
    // that is itself internal to a solid every edge would read as internal.
    for (TopExp_Explorer explorer(face.Oriented(TopAbs_FORWARD), TopAbs_EDGE); explorer.More(); explorer.Next())
    {
        if (explorer.Current().IsSame(edge))
            return explorer.Current().Orientation() == TopAbs_INTERNAL;
    }
    return false;
}

Eigen::AlignedBox3d computeBoundingBox(const TopoDS_Shape& shape)
{
    // The optimal box follows the geometry itself; the plain one is widened by
    // the shape's tolerance and, on a B-spline, encloses its control points.
    constexpr bool USE_TRIANGULATION = false;
    Bnd_Box box;
    BRepBndLib::AddOptimal(shape, box, USE_TRIANGULATION);
    auto minimum = box.CornerMin();
    auto maximum = box.CornerMax();
    return {Meshing::Point3D(minimum.X(), minimum.Y(), minimum.Z()),
            Meshing::Point3D(maximum.X(), maximum.Y(), maximum.Z())};
}

} // namespace
