#include "Readers/OpenCascade/OpenCascadeGeometryCollection.h"

#include <BRepPrimAPI_MakeBox.hxx>
#include <BRep_Builder.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <algorithm>
#include <gtest/gtest.h>
#include <optional>
#include <string>

using Readers::OpenCascadeGeometryCollection;

namespace
{

constexpr size_t FACES_PER_BOX = 6;

TopoDS_Shape makeBox()
{
    return BRepPrimAPI_MakeBox(1.0, 2.0, 3.0).Shape();
}

} // namespace

TEST(OpenCascadeGeometryCollectionTest, FindsEachShapeUnderItsOwnIdInEitherOrientation)
{
    auto box = makeBox();
    OpenCascadeGeometryCollection collection(box);

    ASSERT_EQ(collection.getVertexMap().size(), 8);
    ASSERT_EQ(collection.getEdgeMap().size(), 12);
    ASSERT_EQ(collection.getFaceMap().size(), FACES_PER_BOX);
    ASSERT_EQ(collection.getSolidMap().size(), 1);

    for (auto& [id, vertex] : collection.getVertexMap())
    {
        EXPECT_EQ(collection.findVertexId(vertex), id);
        EXPECT_EQ(collection.findVertexId(TopoDS::Vertex(vertex.Reversed())), id);
    }
    for (auto& [id, edge] : collection.getEdgeMap())
    {
        EXPECT_EQ(collection.findEdgeId(edge), id);
        EXPECT_EQ(collection.findEdgeId(TopoDS::Edge(edge.Reversed())), id);
    }
    for (auto& [id, face] : collection.getFaceMap())
    {
        EXPECT_EQ(collection.findSurfaceId(face), id);
        EXPECT_EQ(collection.findSurfaceId(TopoDS::Face(face.Reversed())), id);
    }
    for (auto& [id, solid] : collection.getSolidMap())
    {
        EXPECT_EQ(collection.findVolumeId(solid), id);
        EXPECT_EQ(collection.findVolumeId(TopoDS::Solid(solid.Reversed())), id);
    }
}

// A face reached through two solids is listed once for each, so it has two ids.
TEST(OpenCascadeGeometryCollectionTest, FaceListedTwiceIsFoundUnderItsAlphabeticallyFirstId)
{
    auto box = makeBox();
    TopoDS_Compound compound;
    BRep_Builder builder;
    builder.MakeCompound(compound);
    builder.Add(compound, box);
    builder.Add(compound, box);
    OpenCascadeGeometryCollection collection(compound);

    auto& faces = collection.getFaceMap();
    ASSERT_EQ(faces.size(), 2 * FACES_PER_BOX);
    for (size_t i = 0; i < FACES_PER_BOX; ++i)
    {
        auto id0 = "face_" + std::to_string(i);
        auto id1 = "face_" + std::to_string(i + FACES_PER_BOX);
        ASSERT_TRUE(faces.at(id0).IsSame(faces.at(id1)));

        auto alphabeticallyFirstId = std::min(id0, id1);
        EXPECT_EQ(collection.findSurfaceId(faces.at(id0)), alphabeticallyFirstId);
        EXPECT_EQ(collection.findSurfaceId(faces.at(id1)), alphabeticallyFirstId);
    }
    // The order is alphabetical, not numerical.
    EXPECT_EQ(collection.findSurfaceId(faces.at("face_4")), "face_10");
}

TEST(OpenCascadeGeometryCollectionTest, ShapesOutsideTheModelHaveNoId)
{
    auto box = makeBox();
    auto otherBox = makeBox();
    OpenCascadeGeometryCollection collection(box);
    OpenCascadeGeometryCollection otherCollection(otherBox);

    EXPECT_EQ(collection.findVertexId(otherCollection.getVertexMap().at("vertex_0")), std::nullopt);
    EXPECT_EQ(collection.findEdgeId(otherCollection.getEdgeMap().at("edge_0")), std::nullopt);
    EXPECT_EQ(collection.findSurfaceId(otherCollection.getFaceMap().at("face_0")), std::nullopt);
    EXPECT_EQ(collection.findVolumeId(otherCollection.getSolidMap().at("solid_0")), std::nullopt);
}

TEST(OpenCascadeGeometryCollectionTest, NullVertexHasNoId)
{
    auto box = makeBox();
    OpenCascadeGeometryCollection collection(box);

    EXPECT_EQ(collection.findVertexId(TopoDS_Vertex()), std::nullopt);
}
