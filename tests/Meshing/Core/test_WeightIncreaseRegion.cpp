#include <algorithm>
#include <cmath>
#include <gtest/gtest.h>
#include <limits>
#include <set>
#include <vector>

#include "Common/Types.h"
#include "Meshing/Connectivity/FaceKey.h"
#include "Meshing/Core/3D/General/MeshingContext3D.h"
#include "Meshing/Core/3D/General/RegularPredicates3D.h"
#include "Meshing/Core/3D/General/WeightIncreaseRegion.h"
#include "Meshing/Core/3D/Volume/Delaunay3D.h"
#include "Meshing/Data/3D/MeshData3D.h"
#include "Meshing/Data/3D/Node3D.h"
#include "Meshing/Data/3D/TetrahedronElement.h"
#include "Meshing/Data/Base/MeshConnectivity.h"

using namespace Meshing;

namespace
{

constexpr int POINT_COUNT = 80;

/// The weights tried, as fractions of the squared distance to the vertex's
/// nearest neighbour. Unevenly spaced, so that some steps add nothing.
const std::vector<double> WEIGHT_FRACTIONS = {0.001, 0.05, 0.051, 0.2, 0.4, 0.401, 0.6, 0.8, 0.95};

/// Fractional parts of multiples of irrational numbers: spread over the unit
/// cube, in general position, and the same on every run.
std::vector<Point3D> spreadPoints()
{
    auto fraction = [](double value)
    { return value - std::floor(value); };
    std::vector<Point3D> points;
    for (int i = 1; i <= POINT_COUNT; ++i)
        points.emplace_back(fraction(i * std::sqrt(2.0)), fraction(i * std::sqrt(3.0)), fraction(i * std::sqrt(5.0)));
    return points;
}

std::set<ElementId> asSet(const std::vector<ElementId>& elements)
{
    return {elements.begin(), elements.end()};
}

} // namespace

class WeightIncreaseRegionTest : public ::testing::Test
{
protected:
    WeightIncreaseRegionTest()
    {
        auto points = spreadPoints();
        auto nodeIds = Delaunay3D::triangulate(context_.getOperations(), points).pointIndexToNodeIdMap;
        for (std::size_t i = 0; i < points.size(); i += 7)
            vertices_.push_back(nodeIds.at(i));
    }

    WeightIncreaseRegion regionOf(NodeId vertex)
    {
        return {vertex, context_.getMeshData(), context_.getConnectivity()};
    }

    std::vector<double> weightsOf(NodeId vertex)
    {
        auto& point = context_.getMeshData().getNode(vertex)->getCoordinates();
        auto nearestSquared = std::numeric_limits<double>::max();
        for (auto& [nodeId, node] : context_.getMeshData().getNodes())
            if (nodeId != vertex)
                nearestSquared = std::min(nearestSquared, (node->getCoordinates() - point).squaredNorm());

        std::vector<double> weights;
        for (auto fraction : WEIGHT_FRACTIONS)
            weights.push_back(fraction * nearestSquared);
        return weights;
    }

    /// The region by definition: the vertex's star and every tetrahedron of the
    /// mesh whose orthosphere contains the vertex at weight.
    std::set<ElementId> scanRegion(NodeId vertex, double weight)
    {
        auto& meshData = context_.getMeshData();
        auto region = asSet(context_.getConnectivity().getNodeElements(vertex));
        for (auto& [elementId, element] : meshData.getElements())
        {
            auto& nodeIds = element->getNodeIds();
            auto node0 = meshData.getNode(nodeIds[0]);
            auto node1 = meshData.getNode(nodeIds[1]);
            auto node2 = meshData.getNode(nodeIds[2]);
            auto node3 = meshData.getNode(nodeIds[3]);
            if (RegularPredicates3D::insidePointOrthosphere(
                    node0->getCoordinates(), node0->getWeight(), node1->getCoordinates(), node1->getWeight(),
                    node2->getCoordinates(), node2->getWeight(), node3->getCoordinates(), node3->getWeight(),
                    meshData.getNode(vertex)->getCoordinates(), weight))
                region.insert(elementId);
        }
        return region;
    }

    /// The tetrahedra outside region that share a face with one inside it.
    std::set<ElementId> neighboursOf(const std::set<ElementId>& region)
    {
        std::set<ElementId> neighbours;
        for (auto elementId : region)
        {
            auto& tetrahedron = dynamic_cast<const TetrahedronElement&>(*context_.getMeshData().getElement(elementId));
            for (auto& faceNodes : tetrahedron.getFaces())
            {
                auto [first, second] = context_.getConnectivity().getFaceElements(FaceKey(faceNodes));
                for (auto neighbour : {first, second})
                    if (neighbour != ElementId::INVALID && !region.contains(neighbour)) neighbours.insert(neighbour);
            }
        }
        return neighbours;
    }

    MeshingContext3D context_;
    std::vector<NodeId> vertices_;
};

TEST_F(WeightIncreaseRegionTest, EachStepMatchesAScanOfTheWholeMesh)
{
    for (auto vertex : vertices_)
    {
        auto region = regionOf(vertex);
        for (auto weight : weightsOf(vertex))
        {
            region.grow(weight);
            EXPECT_EQ(asSet(region.getElements()), scanRegion(vertex, weight));
            EXPECT_EQ(asSet(region.getElements()).size(), region.getElements().size());
        }
    }
}

TEST_F(WeightIncreaseRegionTest, GrowingInStepsMatchesGrowingAtOnce)
{
    for (auto vertex : vertices_)
    {
        auto weights = weightsOf(vertex);
        auto stepped = regionOf(vertex);
        for (auto weight : weights)
            stepped.grow(weight);
        auto direct = regionOf(vertex);
        direct.grow(weights.back());

        EXPECT_EQ(asSet(stepped.getElements()), asSet(direct.getElements()));
    }
}

TEST_F(WeightIncreaseRegionTest, GrowReportsWhetherTheRegionGotLarger)
{
    int growingSteps = 0;
    int idleSteps = 0;
    for (auto vertex : vertices_)
    {
        auto region = regionOf(vertex);
        for (auto weight : weightsOf(vertex))
        {
            auto previousSize = region.getElements().size();
            auto grew = region.grow(weight);
            EXPECT_EQ(grew, region.getElements().size() > previousSize);
            ++(grew ? growingSteps : idleSteps);
        }
    }
    EXPECT_GT(growingSteps, 0);
    EXPECT_GT(idleSteps, 0);
}

TEST_F(WeightIncreaseRegionTest, RejectedNeighboursAreExactlyTheTetrahedraAroundTheRegion)
{
    for (auto vertex : vertices_)
    {
        auto region = regionOf(vertex);
        for (auto weight : weightsOf(vertex))
        {
            region.grow(weight);
            EXPECT_EQ(asSet(region.getRejectedNeighbours()), neighboursOf(asSet(region.getElements())));
        }
    }
}
