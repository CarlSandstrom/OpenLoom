#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "Common/BoundingBox2D.h"
#include "Common/Types.h"

namespace Geometry3D
{

/**
 * @brief The two principal curvatures at a point on a surface.
 *
 * Signed with respect to the normal returned by ISurface3D::getNormal() at
 * the same point: positive means the surface curves TOWARD that normal (the
 * normal points to the concave side), negative means it curves away. A
 * sphere carrying an outward normal therefore has both curvatures equal to
 * -1/radius, and a cylinder has {-1/radius, 0}.
 *
 * minimum <= maximum always. Element size is bounded by the largest
 * magnitude, std::max(|minimum|, |maximum|) -- sizing cares how sharply the
 * surface bends, not which way, so it should take absolute values.
 */
struct PrincipalCurvatures
{
    double minimum = 0.0;
    double maximum = 0.0;
};

/**
 * @brief A surface point and its two first partial derivatives at one
 * parameter point (u, v).
 */
struct SurfaceDerivatives
{
    Meshing::Point3D point;
    Meshing::Vector3D derivativeU;
    Meshing::Vector3D derivativeV;
};

/**
 * @brief A triangulation of a surface's trimmed patch: points on the surface,
 * the surface parameters of each, and triangles indexing into both.
 */
struct SurfaceTriangulation
{
    std::vector<Meshing::Point3D> points;
    std::vector<Meshing::Point2D> parameters; // one per point
    std::vector<std::array<size_t, 3>> triangles;
};

/**
 * @brief Abstract interface for geometric surfaces
 *
 * Provides methods for querying surface properties needed for meshing
 */
class ISurface3D
{
public:
    virtual ~ISurface3D() = default;

    /// Unit normal at (u, v); nullopt where it is not defined (a parametric
    /// pole, a cone apex, a degenerate patch).
    virtual std::optional<Meshing::Vector3D> getNormal(double u, double v) const = 0;
    virtual Meshing::Point3D getPoint(double u, double v) const = 0;
    virtual SurfaceDerivatives getFirstDerivatives(double u, double v) const = 0;
    virtual Common::BoundingBox2D getParameterBounds() const = 0;
    /// Distance from point to the surface; nullopt when it cannot be projected.
    virtual std::optional<double> getGap(const Meshing::Point3D& point) const = 0;
    virtual std::optional<Meshing::Point2D> projectPointToUnderlyingSurface(
        const Meshing::Point3D& point) const = 0;
    virtual std::optional<Meshing::Point2D> projectPointToUnderlyingSurface(
        const Meshing::Point3D& point,
        const Meshing::Point2D& seedUV) const = 0;

    virtual std::string getId() const = 0;

    /**
     * @brief Principal curvatures at parameter point (u, v)
     *
     * Surface counterpart to IEdge3D::getCurvature(). Returns nullopt where
     * curvature is not defined -- a parametric pole or cone apex, a
     * degenerate patch, or an implementation that has no curvature
     * information at all.
     *
     * nullopt is deliberately distinct from a flat {0, 0}: a caller deriving
     * element size from curvature must be able to tell "this surface is
     * planar here" (no size constraint) from "curvature is unknown here"
     * (no information, so no claim either way).
     *
     * Default returns nullopt, so implementations without curvature support
     * (e.g. simple analytic surfaces used in tests) need not provide it.
     */
    virtual std::optional<PrincipalCurvatures> getPrincipalCurvatures(double u, double v) const;

    /**
     * @brief Whether UV parameter point (u, v) lies within this surface's
     * trimmed boundary.
     *
     * The underlying math surface (used by getPoint/getNormal/
     * projectPointToUnderlyingSurface) is generally unbounded or periodic;
     * the trimmed boundary is the actual finite patch the surface occupies
     * on the model. A point can lie exactly on the untrimmed surface while
     * sitting well outside its trimmed patch -- e.g. past the edge where it
     * meets a neighboring surface, or inside a hole.
     *
     * On a periodic surface, (u, v) may lie whole periods outside the
     * surface's own range: the answer is that of the same point inside it.
     *
     * Default is true: surfaces with no independent trim concept (e.g.
     * simple analytic surfaces used in tests) are trimmed nowhere.
     */
    virtual bool isUVWithinTrimmedBoundary(double u, double v) const;

    /**
     * @brief Boxes in the parameter plane that together contain every curve
     * across which isUVWithinTrimmedBoundary() changes its answer.
     *
     * Those are the trim curves and, in a periodic direction, their copies a
     * whole number of periods away. An implementation may classify against an
     * approximation of its curves, so a caller should keep some distance from
     * a box before it takes one point's answer for another's.
     *
     * Every trim curve is covered, so a part of the patch too narrow for any
     * of a caller's samples to fall inside it still has boxes along its sides.
     *
     * Each box is at most maximumUExtent wide in u or at most maximumVExtent
     * in v; it may be long in the other direction. Only a curve far longer
     * than the extents can get larger boxes.
     *
     * Returns nullopt when the curves are not known, or when the outline has
     * an opening wider than the extents or is otherwise one the
     * implementation cannot classify by, where the answer can change away
     * from every curve. That is distinct from an empty list,
     * which means there are no trim curves. Default returns nullopt.
     */
    virtual std::optional<std::vector<Common::BoundingBox2D>> getTrimCurveBounds(double maximumUExtent,
                                                                                 double maximumVExtent) const;

    /**
     * @brief A triangulation of the trimmed patch whose triangles deviate
     * from the surface by at most deflection, following the trim curves.
     *
     * Returns nullopt when the surface cannot provide one. Default returns
     * nullopt: surfaces with no trim concept of their own (e.g. simple
     * analytic surfaces used in tests) have nothing to follow.
     */
    virtual std::optional<SurfaceTriangulation> triangulateTrimmedPatch(double deflection) const;
};

} // namespace Geometry3D