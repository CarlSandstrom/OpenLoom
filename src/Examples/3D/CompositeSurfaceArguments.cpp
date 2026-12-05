#include "CompositeSurfaceArguments.h"

#include "Meshing/Data/3D/BoundaryDefectReport3D.h"

#include <algorithm>
#include <sstream>

namespace
{

constexpr const char* COMPOSITE_OPTION = "--composite";

std::optional<Topology3D::CompositeSurface> parseComposite(const std::string& value);

} // namespace

std::optional<std::vector<Topology3D::CompositeSurface>> CompositeSurfaceArguments::parse(
    const std::vector<std::string>& arguments)
{
    std::vector<Topology3D::CompositeSurface> composites;
    for (std::size_t index = 0; index < arguments.size(); index += 2)
    {
        if (arguments[index] != COMPOSITE_OPTION || index + 1 == arguments.size()) return std::nullopt;
        auto composite = parseComposite(arguments[index + 1]);
        if (!composite) return std::nullopt;
        composites.push_back(std::move(*composite));
    }
    return composites;
}

void CompositeSurfaceArguments::printDefects(std::ostream& stream,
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

namespace
{

/// `<id>=<face>,<face>,...`; nullopt when the id or a face is empty.
std::optional<Topology3D::CompositeSurface> parseComposite(const std::string& value)
{
    auto separator = value.find('=');
    if (separator == std::string::npos || separator == 0) return std::nullopt;

    Topology3D::CompositeSurface composite{value.substr(0, separator), {}};
    std::istringstream surfaceList(value.substr(separator + 1));
    std::string surfaceId;
    while (std::getline(surfaceList, surfaceId, ','))
    {
        if (surfaceId.empty()) return std::nullopt;
        composite.surfaceIds.push_back(surfaceId);
    }
    if (composite.surfaceIds.empty()) return std::nullopt;
    return composite;
}

} // namespace
