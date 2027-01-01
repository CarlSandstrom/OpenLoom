#include "Meshing/Core/3D/General/NearbySurfaceIndex.h"

#include "Common/BoundingBox2D.h"
#include "Geometry/3D/Base/ISurface3D.h"

#include <algorithm>
#include <cmath>

namespace Meshing
{

namespace
{

constexpr int CELLS_PER_DIRECTION = 16;

// A cell is sampled at its corners and half way between them, where the
// surface is furthest from the triangles if it bends evenly.
constexpr int INTERVALS_PER_CELL = 2;
constexpr int INTERVALS_PER_DIRECTION = INTERVALS_PER_CELL * CELLS_PER_DIRECTION;

// Safety margins: the distance is measured at those few points only, and a
// point on the surface is itself only known to within the tolerance.
constexpr double REACH_PER_DEVIATION = 4.0;
constexpr double REACH_PER_TOLERANCE = 10.0;

/// The surface at INTERVALS_PER_DIRECTION + 1 parameters in each direction, row by row.
std::vector<Point3D> samplePoints(const Geometry3D::ISurface3D& surface);
double distanceToMiddle(const Point3D& point, const Point3D& end0, const Point3D& end1);

} // namespace

NearbySurfaceIndex::NearbySurfaceIndex(const std::vector<const Geometry3D::ISurface3D*>& surfaces, double tolerance)
{
    std::vector<Eigen::AlignedBox3d> boxes;
    for (std::size_t surfaceIndex = 0; surfaceIndex < surfaces.size(); ++surfaceIndex)
    {
        auto points = samplePoints(*surfaces[surfaceIndex]);
        for (int cellRow = 0; cellRow < CELLS_PER_DIRECTION; ++cellRow)
        {
            for (int cellColumn = 0; cellColumn < CELLS_PER_DIRECTION; ++cellColumn)
            {
                auto pointAt = [&](int columnOffset, int rowOffset) -> const Point3D&
                {
                    auto row = INTERVALS_PER_CELL * cellRow + rowOffset;
                    auto column = INTERVALS_PER_CELL * cellColumn + columnOffset;
                    return points[row * (INTERVALS_PER_DIRECTION + 1) + column];
                };
                auto& corner00 = pointAt(0, 0);
                auto& corner10 = pointAt(2, 0);
                auto& corner01 = pointAt(0, 2);
                auto& corner11 = pointAt(2, 2);

                auto deviation = std::max({distanceToMiddle(pointAt(1, 1), corner00, corner11), // the shared edge
                                           distanceToMiddle(pointAt(1, 0), corner00, corner10),
                                           distanceToMiddle(pointAt(1, 2), corner01, corner11),
                                           distanceToMiddle(pointAt(0, 1), corner00, corner01),
                                           distanceToMiddle(pointAt(2, 1), corner10, corner11)});
                auto reach = REACH_PER_DEVIATION * deviation + REACH_PER_TOLERANCE * tolerance;
                cells_.push_back({surfaceIndex,
                                  {Eigen::Hyperplane<double, 3>::Through(corner00, corner10, corner11),
                                   Eigen::Hyperplane<double, 3>::Through(corner00, corner11, corner01)},
                                  reach});

                Eigen::AlignedBox3d box;
                box.extend(corner00).extend(corner10).extend(corner01).extend(corner11);
                Point3D margin = Point3D::Constant(reach);
                boxes.emplace_back(box.min() - margin, box.max() + margin);
            }
        }
    }
    tree_ = BoundingBoxTree(boxes);
}

std::set<std::size_t> NearbySurfaceIndex::findNear(const Point3D& point) const
{
    std::set<std::size_t> surfaceIndices;
    // The boxes are widened already, so only those that hold the point count.
    auto searchDistance = 0.0;
    tree_.visitWithin(point, searchDistance, [&](std::size_t cellIndex)
                      {
                          auto& cell = cells_[cellIndex];
                          if (std::ranges::any_of(cell.trianglePlanes, [&](auto& plane)
                                                  { return plane.absDistance(point) <= cell.reach; }))
                              surfaceIndices.insert(cell.surfaceIndex); });
    return surfaceIndices;
}

namespace
{

std::vector<Point3D> samplePoints(const Geometry3D::ISurface3D& surface)
{
    auto bounds = surface.getParameterBounds();
    std::vector<Point3D> points;
    for (int row = 0; row <= INTERVALS_PER_DIRECTION; ++row)
    {
        for (int column = 0; column <= INTERVALS_PER_DIRECTION; ++column)
        {
            points.push_back(surface.getPoint(
                std::lerp(bounds.getUMin(), bounds.getUMax(), static_cast<double>(column) / INTERVALS_PER_DIRECTION),
                std::lerp(bounds.getVMin(), bounds.getVMax(), static_cast<double>(row) / INTERVALS_PER_DIRECTION)));
        }
    }
    return points;
}

double distanceToMiddle(const Point3D& point, const Point3D& end0, const Point3D& end1)
{
    return (point - 0.5 * (end0 + end1)).norm();
}

} // namespace

} // namespace Meshing
