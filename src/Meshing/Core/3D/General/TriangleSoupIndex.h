#pragma once

#include "Common/Types.h"

#include <array>
#include <cstddef>
#include <vector>

namespace Meshing
{

/**
 * @brief A fixed set of triangles with a uniform spatial grid over them,
 * answering "where does this segment cross them?", decided exactly.
 *
 * Nothing here knows what the triangles approximate: they are an unstructured
 * soup of independent triangles (no shared-vertex or adjacency information),
 * bounded by their own extent, and the only query is the exact segment
 * crossing test. SurfaceTessellation builds one per CAD surface, but the index
 * itself is general.
 *
 * Without the grid, each query would scan every triangle. Each triangle is
 * instead registered in every cell its bounding box overlaps, and a query
 * visits only the cells the segment passes through. For the short
 * segments that dominate RCDT refinement (dual Voronoi edges) that is a small
 * fraction of the cells, so the cost drops from the whole soup to the handful
 * of triangles near the segment.
 *
 * Built in one call rather than triangle by triangle, so there is no
 * half-built state in which a query could silently miss triangles.
 */
class TriangleSoupIndex
{
public:
    using Triangle = std::array<Point3D, 3>;

    /// A crossing point, the triangle it lies in (its position in the vector
    /// given to build()), and its barycentric weights in that triangle.
    struct Crossing
    {
        Point3D point;
        size_t triangleIndex;
        std::array<double, 3> barycentricWeights;
    };

    /// Replaces the contents with these triangles and indexes them.
    void build(const std::vector<Triangle>& triangles);

    /// Where segment (a, b) crosses the soup: one crossing for each triangle it
    /// crosses, nearest to target first, equally near ones in the order the
    /// triangles were given to build(). Whether a triangle is crossed is
    /// decided exactly by RobustPredicates3D::segmentCrossesTriangle, run only
    /// on triangles in the cells along the segment whose bounding box overlaps
    /// the segment's own (a triangle outside that can't possibly be crossed,
    /// so the exact -- much more expensive -- predicate only runs on
    /// candidates that survive this cheap prefilter). The point itself is computed in
    /// floating point from the triangle's plane.
    std::vector<Crossing> findCrossings(const Point3D& a, const Point3D& b, const Point3D& target) const;

    /// The soup's bounding box, padded so that every segment findCrossings()
    /// finds a crossing for meets it, also after rounding in the caller's own
    /// test. Empty for an empty soup.
    Eigen::AlignedBox3d getBounds() const;

private:
    struct BoundedTriangle
    {
        Triangle vertices;
        Point3D boundsMin;
        Point3D boundsMax;
    };

    struct CellCoordinates
    {
        size_t x;
        size_t y;
        size_t z;
    };

    /// The cell containing point, clamped to the grid for a point outside it.
    CellCoordinates cellContaining(const Point3D& point) const;

    /// The cells segment (a, b) passes through, in order, after clipping it to
    /// the grid (a 3D grid walk), correct up to tolerance_. Empty when the
    /// segment misses the grid.
    std::vector<size_t> cellsAlongSegment(const Point3D& a, const Point3D& b) const;
    size_t cellIndex(const CellCoordinates& cell) const;

    /// The triangles registered in the cells along segment (a, b) whose
    /// bounding box overlaps the segment's, each once, in ascending order.
    std::vector<size_t> trianglesNearSegment(const Point3D& a, const Point3D& b) const;

    std::vector<BoundedTriangle> triangles_;

    // The grid: resolution_ cells along each axis, cell (x, y, z)
    // spanning gridMin_ + cellSize_ * (x, y, z) and one cellSize_ further;
    // gridMin_ and gridMax_ bound the soup. Each cell holds the indices into
    // triangles_ of the triangles whose bounding box, grown by tolerance_,
    // overlaps it, so a triangle near a cell boundary appears in more than one
    // cell. Empty until build() runs, and stays empty for an empty soup.
    Point3D gridMin_ = Point3D::Zero();
    Point3D gridMax_ = Point3D::Zero();
    Point3D cellSize_ = Point3D::Ones();
    double tolerance_ = 0.0;
    size_t resolution_ = 0;
    std::vector<std::vector<size_t>> cells_; // indexed by cellIndex()
};

} // namespace Meshing
