#include "Meshing/Core/3D/General/EdgeWedgeAngle.h"

#include "Common/Exceptions/MeshException.h"
#include "Common/Types.h"
#include "Geometry/3D/Base/IEdge3D.h"
#include "Geometry/3D/Base/ISurface3D.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace Meshing
{

namespace
{

constexpr int SAMPLE_COUNT = 5;

std::optional<Vector3D> inwardDirection(const Geometry3D::ISurface3D& surface,
                                        const Point3D& point,
                                        const Vector3D& tangent,
                                        double probeDistance);
bool projectsInsideTrim(const Geometry3D::ISurface3D& surface, const Point3D& point);

} // namespace

std::optional<double> EdgeWedgeAngle::measure(const Geometry3D::IEdge3D& edge,
                                              const Geometry3D::ISurface3D& surface0,
                                              const Geometry3D::ISurface3D& surface1,
                                              double probeDistance)
{
    if (!std::isfinite(probeDistance) || probeDistance <= 0.0)
    {
        OPENLOOM_THROW_MESH(INVALID_OPERATION, "EdgeWedgeAngle: the probe distance must be finite and strictly positive");
    }

    auto [parameterStart, parameterEnd] = edge.getParameterBounds();
    double smallestAngle = 180.0;
    for (int sample = 1; sample <= SAMPLE_COUNT; ++sample)
    {
        double parameter = parameterStart + (parameterEnd - parameterStart) * sample / (SAMPLE_COUNT + 1);
        auto point = edge.getPoint(parameter);
        Vector3D tangent = edge.getTangent(parameter);
        if (tangent.norm() == 0.0) return std::nullopt;
        tangent.normalize();

        auto direction0 = inwardDirection(surface0, point, tangent, probeDistance);
        auto direction1 = inwardDirection(surface1, point, tangent, probeDistance);
        if (!direction0 || !direction1) return std::nullopt;

        double cosine = std::clamp(direction0->dot(*direction1), -1.0, 1.0);
        smallestAngle = std::min(smallestAngle, std::acos(cosine) * 180.0 / std::numbers::pi);
    }
    return smallestAngle;
}

namespace
{

// The direction in which the surface leaves the curve at point, or nullopt
// when it cannot be told.
std::optional<Vector3D> inwardDirection(const Geometry3D::ISurface3D& surface,
                                        const Point3D& point,
                                        const Vector3D& tangent,
                                        double probeDistance)
{
    auto uv = surface.projectPointToUnderlyingSurface(point);
    if (!uv) return std::nullopt;
    auto normal = surface.getNormal(uv->x(), uv->y());
    if (!normal) return std::nullopt;

    Vector3D across = normal->cross(tangent);
    if (across.norm() == 0.0) return std::nullopt;
    across.normalize();

    bool forwardInside = projectsInsideTrim(surface, point + probeDistance * across);
    bool backwardInside = projectsInsideTrim(surface, point - probeDistance * across);
    if (forwardInside == backwardInside) return std::nullopt;
    return forwardInside ? across : Vector3D(-across);
}

bool projectsInsideTrim(const Geometry3D::ISurface3D& surface, const Point3D& point)
{
    auto uv = surface.projectPointToUnderlyingSurface(point);
    return uv && surface.isUVWithinTrimmedBoundary(uv->x(), uv->y());
}

} // namespace

} // namespace Meshing
