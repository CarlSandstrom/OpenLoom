#pragma once

#include <optional>

namespace Geometry3D
{
class IEdge3D;
class ISurface3D;
} // namespace Geometry3D

namespace Meshing
{

/**
 * @brief The angle, in degrees, between two surfaces across a curve they
 * share: 180 where they continue each other flat, 90 at a right-angle step.
 *
 * At a point P on the curve with unit tangent T, each surface leaves the curve
 * in the direction D = +-normalize(N x T), N its normal where P projects. The
 * sign is the one whose probe P + probeDistance * D projects inside the
 * surface's trim; exactly one must. The angle at P is acos(D0 . D1).
 *
 * The curve is sampled at 5 interior points, parameter fractions 1/6 to 5/6,
 * and the smallest angle is the result. The probe must stay inside both
 * surfaces, so probeDistance is a fraction of the narrower one's width.
 */
class EdgeWedgeAngle
{
public:
    /// nullopt when any sample fails: the curve's tangent is zero, a
    /// projection or normal is not defined, the normal is parallel to the
    /// tangent, or not exactly one direction lands inside a surface. Throws
    /// MeshException unless probeDistance is finite and strictly positive.
    static std::optional<double> measure(const Geometry3D::IEdge3D& edge,
                                         const Geometry3D::ISurface3D& surface0,
                                         const Geometry3D::ISurface3D& surface1,
                                         double probeDistance);
};

} // namespace Meshing
