#include "Geometry/3D/Base/ISurface3D.h"

namespace Geometry3D
{

std::optional<PrincipalCurvatures> ISurface3D::getPrincipalCurvatures(double /*u*/,
                                                                      double /*v*/) const
{
    return std::nullopt;
}

bool ISurface3D::isUVWithinTrimmedBoundary(double /*u*/, double /*v*/) const
{
    return true;
}

std::optional<std::vector<Common::BoundingBox2D>> ISurface3D::getTrimCurveBounds(double /*maximumUExtent*/,
                                                                                 double /*maximumVExtent*/) const
{
    return std::nullopt;
}

std::optional<SurfaceTriangulation> ISurface3D::triangulateTrimmedPatch(double /*deflection*/) const
{
    return std::nullopt;
}

} // namespace Geometry3D
