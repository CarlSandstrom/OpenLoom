#include <gtest/gtest.h>

#include "Common/Types.h"
#include "Meshing/Core/3D/General/BoundingBoxTree.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

using namespace Meshing;

namespace
{

constexpr int BOX_COUNT = 300;

// Boxes scattered over about [-10, 10]^3, from nearly a point to 2.4 wide.
std::vector<Eigen::AlignedBox3d> scatteredBoxes()
{
    std::vector<Eigen::AlignedBox3d> boxes;
    for (int i = 0; i < BOX_COUNT; ++i)
    {
        Point3D centre(10.0 * std::sin(1.7 * i), 10.0 * std::sin(2.9 * i + 1.0), 10.0 * std::cos(4.3 * i));
        Point3D halfSize(0.01 + 0.3 * (i % 5), 0.01 + 0.4 * (i % 4), 0.01 + 0.2 * (i % 7));
        boxes.emplace_back(centre - halfSize, centre + halfSize);
    }
    return boxes;
}

std::vector<Point3D> queryPoints()
{
    std::vector<Point3D> points{{0.0, 0.0, 0.0}, {40.0, -3.0, 2.0}};
    for (int i = 0; i < 40; ++i)
        points.emplace_back(12.0 * std::cos(0.9 * i), 12.0 * std::sin(2.3 * i), 12.0 * std::sin(3.1 * i + 0.5));
    return points;
}

std::vector<std::size_t> visitedWithin(const BoundingBoxTree& tree, const Point3D& point, double bound)
{
    std::vector<std::size_t> visited;
    tree.visitWithin(point, bound, [&](std::size_t index)
                     { visited.push_back(index); });
    std::ranges::sort(visited);
    return visited;
}

std::vector<std::size_t> visitedAlongSegment(const BoundingBoxTree& tree, const Point3D& a, const Point3D& b)
{
    std::vector<std::size_t> visited;
    tree.visitAlongSegment(a, b, [&](std::size_t index)
                           { visited.push_back(index); });
    std::ranges::sort(visited);
    return visited;
}

// Separating axes: the coordinate axes, and their cross products with the
// segment. A different method than the tree's own clipping.
bool segmentMeetsBox(const Point3D& a, const Point3D& b, const Eigen::AlignedBox3d& box)
{
    Point3D halfSize = box.sizes() / 2.0;
    Point3D halfSegment = (b - a) / 2.0;
    Point3D offset = (a + b) / 2.0 - box.center();
    for (int axis = 0; axis < 3; ++axis)
    {
        if (std::abs(offset[axis]) > halfSize[axis] + std::abs(halfSegment[axis])) return false;

        Point3D normal = Point3D::Unit(axis).cross(halfSegment);
        if (std::abs(offset.dot(normal)) > halfSize.dot(normal.cwiseAbs())) return false;
    }
    return true;
}

std::vector<std::size_t> boxesAlongSegment(const std::vector<Eigen::AlignedBox3d>& boxes,
                                           const Point3D& a,
                                           const Point3D& b)
{
    std::vector<std::size_t> met;
    for (std::size_t index = 0; index < boxes.size(); ++index)
        if (segmentMeetsBox(a, b, boxes[index])) met.push_back(index);
    return met;
}

} // namespace

TEST(BoundingBoxTreeTest, VisitWithin_FixedBound_VisitsExactlyTheBoxesWithinIt)
{
    auto boxes = scatteredBoxes();
    BoundingBoxTree tree(boxes);
    for (auto& point : queryPoints())
        for (auto bound : {0.0, 0.5, 3.0, 12.0, 100.0})
        {
            std::vector<std::size_t> expected;
            for (std::size_t index = 0; index < boxes.size(); ++index)
                if (boxes[index].exteriorDistance(point) <= bound) expected.push_back(index);
            EXPECT_EQ(visitedWithin(tree, point, bound), expected) << "bound " << bound << " at " << point.transpose();
        }
}

TEST(BoundingBoxTreeTest, VisitWithin_BoundEqualToTheDistance_VisitsTheBox)
{
    auto boxes = scatteredBoxes();
    BoundingBoxTree tree(boxes);
    Point3D point(40.0, -3.0, 2.0);
    for (std::size_t index = 0; index < boxes.size(); ++index)
        EXPECT_TRUE(std::ranges::binary_search(visitedWithin(tree, point, boxes[index].exteriorDistance(point)), index));
}

TEST(BoundingBoxTreeTest, VisitWithin_VisitorLowersTheBound_FindsTheNearestBox)
{
    auto boxes = scatteredBoxes();
    BoundingBoxTree tree(boxes);
    for (auto& point : queryPoints())
    {
        auto expected = std::numeric_limits<double>::infinity();
        for (auto& box : boxes)
            expected = std::min(expected, box.exteriorDistance(point));

        auto nearest = std::numeric_limits<double>::infinity();
        int visitCount = 0;
        tree.visitWithin(point, nearest, [&](std::size_t index)
                         {
                             nearest = std::min(nearest, boxes[index].exteriorDistance(point));
                             ++visitCount; });
        EXPECT_EQ(nearest, expected);
        EXPECT_LT(visitCount, BOX_COUNT / 2) << "lowering the bound did not narrow the search";
    }
}

TEST(BoundingBoxTreeTest, VisitAlongSegment_VisitsExactlyTheBoxesMet)
{
    auto boxes = scatteredBoxes();
    BoundingBoxTree tree(boxes);
    auto points = queryPoints();
    std::size_t metCount = 0;
    for (std::size_t i = 0; i + 1 < points.size(); ++i)
    {
        auto expected = boxesAlongSegment(boxes, points[i], points[i + 1]);
        metCount += expected.size();
        EXPECT_EQ(visitedAlongSegment(tree, points[i], points[i + 1]), expected) << "segment " << i;
    }
    EXPECT_GT(metCount, 0u);
}

TEST(BoundingBoxTreeTest, VisitAlongSegment_ParallelToAnAxis_VisitsExactlyTheBoxesMet)
{
    auto boxes = scatteredBoxes();
    BoundingBoxTree tree(boxes);
    for (int axis = 0; axis < 3; ++axis)
        for (auto& box : boxes)
        {
            Point3D a = box.center() - 15.0 * Point3D::Unit(axis);
            Point3D b = box.center() + 15.0 * Point3D::Unit(axis);
            auto expected = boxesAlongSegment(boxes, a, b);
            EXPECT_FALSE(expected.empty());
            EXPECT_EQ(visitedAlongSegment(tree, a, b), expected);
        }
}

TEST(BoundingBoxTreeTest, VisitAlongSegment_InAFaceOfABox_VisitsTheBox)
{
    auto boxes = scatteredBoxes();
    BoundingBoxTree tree(boxes);
    for (std::size_t index = 0; index < boxes.size(); ++index)
    {
        auto& box = boxes[index];
        Point3D a(box.min().x(), box.min().y(), box.max().z());
        Point3D b(box.max().x(), box.max().y(), box.max().z());
        EXPECT_TRUE(std::ranges::binary_search(visitedAlongSegment(tree, a, b), index));
    }
}

TEST(BoundingBoxTreeTest, VisitAlongSegment_MissingEverything_VisitsNothing)
{
    BoundingBoxTree tree(scatteredBoxes());
    EXPECT_TRUE(visitedAlongSegment(tree, {20.0, -20.0, 0.0}, {20.0, 20.0, 1.0}).empty());
    EXPECT_TRUE(visitedAlongSegment(tree, {20.0, 0.0, 0.0}, {30.0, 0.0, 0.0}).empty());
}

TEST(BoundingBoxTreeTest, EmptyBoxIsNeverVisited)
{
    BoundingBoxTree tree({Eigen::AlignedBox3d(), Eigen::AlignedBox3d(Point3D::Zero(), Point3D::Ones())});
    EXPECT_EQ(visitedWithin(tree, Point3D::Zero(), std::numeric_limits<double>::infinity()),
              std::vector<std::size_t>{1});
    EXPECT_EQ(visitedAlongSegment(tree, Point3D::Zero(), Point3D::Ones()), std::vector<std::size_t>{1});
}

TEST(BoundingBoxTreeTest, EmptyTreeVisitsNothing)
{
    BoundingBoxTree tree(std::vector<Eigen::AlignedBox3d>{});
    EXPECT_TRUE(visitedWithin(tree, Point3D::Zero(), std::numeric_limits<double>::infinity()).empty());
    EXPECT_TRUE(visitedAlongSegment(tree, Point3D::Zero(), Point3D::Ones()).empty());
}
