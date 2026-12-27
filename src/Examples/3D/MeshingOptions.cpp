#include "MeshingOptions.h"

#include <charconv>
#include <cstddef>
#include <sstream>

namespace
{

constexpr const char* COMPOSITE_OPTION = "--composite";
constexpr const char* MINIMUM_FEATURE_WIDTH_OPTION = "--minimum-feature-width";
constexpr const char* MAXIMUM_ELEMENT_SIZE_OPTION = "--maximum-element-size";
constexpr const char* CHORD_TOLERANCE_OPTION = "--chord-tolerance";
constexpr const char* MAXIMUM_INSERTIONS_OPTION = "--maximum-insertions";

std::optional<Topology3D::CompositeSurface> parseComposite(const std::string& value);
template <typename Number, typename Target>
bool parseNumber(const std::string& value, Target& target);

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
            if (!parseNumber<double>(value, options.qualitySettings.minimumFeatureWidth)) return std::nullopt;
        }
        else if (arguments[index] == MAXIMUM_ELEMENT_SIZE_OPTION)
        {
            if (!parseNumber<double>(value, options.qualitySettings.maximumElementSize)) return std::nullopt;
        }
        else if (arguments[index] == CHORD_TOLERANCE_OPTION)
        {
            if (!parseNumber<double>(value, options.qualitySettings.chordDeviationTolerance)) return std::nullopt;
        }
        else if (arguments[index] == MAXIMUM_INSERTIONS_OPTION)
        {
            if (!parseNumber<std::size_t>(value, options.qualitySettings.maxRefinementIterations)) return std::nullopt;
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

/// Reads the whole of @p value as a Number into @p target; false, leaving
/// target alone, when any of it is not one.
template <typename Number, typename Target>
bool parseNumber(const std::string& value, Target& target)
{
    Number number{};
    auto end = value.data() + value.size();
    auto [last, error] = std::from_chars(value.data(), end, number);
    if (error != std::errc() || last != end) return false;
    target = number;
    return true;
}

} // namespace
