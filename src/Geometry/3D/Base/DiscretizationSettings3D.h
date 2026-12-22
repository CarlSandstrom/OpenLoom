#pragma once

#include <concepts>
#include <cstddef>
#include <numbers>
#include <optional>

namespace Geometry3D
{

/**
 * @brief Settings for discretizing 3D geometry into mesh points
 *
 * Encapsulates parameters that control how the corners and edges of a model are
 * converted into discrete point sets for meshing.
 *
 * Edge discretization supports two modes (angle-based takes priority):
 *  - Angle-based: inserts a point whenever the tangent direction changes by
 *    more than maxAngleBetweenSegments. Straight edges produce no interior
 *    points; curved edges are resolved adaptively.
 *  - Fixed-count: divides every edge into numberOfSegmentsPerEdge uniform segments.
 */
class DiscretizationSettings3D
{
public:
    /**
     * @brief Default constructor — angle-based with π/4 (45°).
     */
    DiscretizationSettings3D() = default;

    /**
     * @brief Edge spacing by fixed segment count, by maximum angle, or both
     *        (the angle takes priority).
     * @param numberOfSegmentsPerEdge   Fixed segment count (nullopt = not used).
     * @param maxAngleBetweenSegments  Max tangent-angle change per segment (nullopt = not used).
     */
    DiscretizationSettings3D(std::optional<size_t> numberOfSegmentsPerEdge,
                             std::optional<double> maxAngleBetweenSegments) :
        numberOfSegmentsPerEdge_(numberOfSegmentsPerEdge),
        maxAngleBetweenSegments_(maxAngleBetweenSegments)
    {
    }

    /// An integer angle is refused: (8, 2) used to mean 8 segments and 2 surface
    /// samples, and would otherwise compile as 8 segments and a 2-radian angle.
    template <std::integral Angle>
    DiscretizationSettings3D(std::optional<size_t> numberOfSegmentsPerEdge, Angle maxAngleBetweenSegments) = delete;

    std::optional<size_t> getNumberOfSegmentsPerEdge() const { return numberOfSegmentsPerEdge_; }
    std::optional<double> getMaxAngleBetweenSegments() const { return maxAngleBetweenSegments_; }

private:
    std::optional<size_t> numberOfSegmentsPerEdge_ = std::nullopt;
    std::optional<double> maxAngleBetweenSegments_ = std::numbers::pi / 4.0;
};

} // namespace Geometry3D
