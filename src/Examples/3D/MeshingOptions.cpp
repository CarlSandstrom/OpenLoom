#include "MeshingOptions.h"

#include <charconv>
#include <sstream>

namespace
{

constexpr const char* COMPOSITE_OPTION = "--composite";
constexpr const char* MINIMUM_FEATURE_WIDTH_OPTION = "--minimum-feature-width";

std::optional<Topology3D::CompositeSurface> parseComposite(const std::string& value);
std::optional<double> parseNumber(const std::string& value);

} // namespace

std::optional<MeshingOptions> MeshingOptions::parse(const std::vector<std::string>& arguments)
{
    MeshingOptions options;
    for (std::size_t index = 0; index < arguments.size(); index += 2)
    {
        if (index + 1 == arguments.size()) return std::nullopt;
        auto& value = arguments[index + 1];
        if (arguments[index] == COMPOSITE_OPTION)
        {
            auto composite = parseComposite(value);
            if (!composite) return std::nullopt;
            options.composites.push_back(std::move(*composite));
        }
        else if (arguments[index] == MINIMUM_FEATURE_WIDTH_OPTION)
        {
            options.minimumFeatureWidth = parseNumber(value);
            if (!options.minimumFeatureWidth) return std::nullopt;
        }
        else
            return std::nullopt;
    }
    return options;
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

/// The whole of @p value as a number; nullopt when any of it is not.
std::optional<double> parseNumber(const std::string& value)
{
    double number = 0.0;
    auto end = value.data() + value.size();
    auto [last, error] = std::from_chars(value.data(), end, number);
    if (error != std::errc() || last != end) return std::nullopt;
    return number;
}

} // namespace
