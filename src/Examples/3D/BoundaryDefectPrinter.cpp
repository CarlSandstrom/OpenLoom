#include "BoundaryDefectPrinter.h"

#include "Meshing/Data/3D/BoundaryDefectReport3D.h"

#include <algorithm>
#include <cstddef>
#include <sstream>
#include <string>

namespace
{

std::string formatPoint(const Meshing::Point3D& point);

} // namespace

void BoundaryDefectPrinter::printDefectCount(std::ostream& stream, const Meshing::BoundaryDefectReport3D& report)
{
    auto belowMinimumFeatureWidth = std::ranges::count_if(report.defects, [](const Meshing::BoundaryDefect3D& defect)
                                                          { return defect.belowMinimumFeatureWidth; });
    stream << "Boundary defects: " << report.defects.size();
    if (belowMinimumFeatureWidth > 0) stream << " (" << belowMinimumFeatureWidth << " below the minimum feature width)";
    stream << "\n";
}

void BoundaryDefectPrinter::printCompositeDefectCounts(std::ostream& stream,
                                                       const std::vector<Topology3D::CompositeSurface>& composites,
                                                       const Meshing::BoundaryDefectReport3D& report)
{
    for (auto& composite : composites)
    {
        auto count = std::ranges::count_if(report.defects, [&](const Meshing::BoundaryDefect3D& defect)
                                           { return defect.surfaceId == composite.id; });
        stream << "composite " << composite.id << ": " << count << " boundary defects\n";
    }
}

void BoundaryDefectPrinter::printNarrowSurfaces(std::ostream& stream, const Meshing::BoundaryDefectReport3D& report)
{
    for (auto& narrowSurface : report.narrowSurfaces)
        stream << "narrow surface " << narrowSurface.surfaceId << ": width " << narrowSurface.width << ", between "
               << formatPoint(narrowSurface.points[0]) << " and " << formatPoint(narrowSurface.points[1]) << "\n";
}

void BoundaryDefectPrinter::printUnmeshedSurfaces(std::ostream& stream, const Meshing::BoundaryDefectReport3D& report)
{
    for (auto& surfaceId : report.unmeshedSurfaceIds)
        stream << "unmeshed surface " << surfaceId << "\n";
}

void BoundaryDefectPrinter::printAutomaticComposites(std::ostream& stream,
                                                     const Meshing::BoundaryDefectReport3D& report)
{
    for (auto& composite : report.automaticComposites)
    {
        stream << "automatic composite " << composite.id << ":";
        for (std::size_t index = 0; index < composite.surfaceIds.size(); ++index)
            stream << (index == 0 ? " " : ", ") << composite.surfaceIds[index];
        stream << "\n";
    }
}

void BoundaryDefectPrinter::printRemovedSlits(std::ostream& stream, const Meshing::BoundaryDefectReport3D& report)
{
    for (auto& slit : report.removedSlits)
        stream << "removed slit: " << slit.surfaceIds[0] << ", " << slit.surfaceIds[1] << "\n";
}

namespace
{

std::string formatPoint(const Meshing::Point3D& point)
{
    std::ostringstream stream;
    stream << "(" << point.x() << ", " << point.y() << ", " << point.z() << ")";
    return stream.str();
}

} // namespace
