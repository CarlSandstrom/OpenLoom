#include "MeshingOptions.h"

#include <charconv>
#include <sstream>

namespace
{

constexpr const char* COMPOSITE_OPTION = "--composite";
constexpr const char* MINIMUM_FEATURE_WIDTH_OPTION = "--minimum-feature-width";
constexpr const char* MAXIMUM_ELEMENT_SIZE_OPTION = "--maximum-element-size";
constexpr const char* CHORD_TOLERANCE_OPTION = "--chord-tolerance";
constexpr const char* MAXIMUM_INSERTIONS_OPTION = "--maximum-insertions";

std::optional<Topology3D::CompositeSurface> parseComposite(const std::string& value);
template <typename Number>
std::optional<Number> parseNumber(const std::string& value);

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
            options.minimumFeatureWidth = parseNumber<double>(value);
            if (!options.minimumFeatureWidth) return std::nullopt;
        }
        else if (arguments[index] == MAXIMUM_ELEMENT_SIZE_OPTION)
        {
            options.maximumElementSize = parseNumber<double>(value);
            if (!options.maximumElementSize) return std::nullopt;
        }
        else if (arguments[index] == CHORD_TOLERANCE_OPTION)
        {
            options.chordTolerance = parseNumber<double>(value);
            if (!options.chordTolerance) return std::nullopt;
        }
        else if (arguments[index] == MAXIMUM_INSERTIONS_OPTION)
        {
            options.maximumInsertions = parseNumber<std::size_t>(value);
            if (!options.maximumInsertions) return std::nullopt;
        }
        else
            return std::nullopt;
    }
    return options;
}

Meshing::SurfaceMesh3DQualitySettings MeshingOptions::qualitySettings() const
{
    Meshing::SurfaceMesh3DQualitySettings settings;
    settings.minimumFeatureWidth = minimumFeatureWidth;
    settings.maximumElementSize = maximumElementSize;
    settings.chordDeviationTolerance = chordTolerance.value_or(settings.chordDeviationTolerance);
    settings.maxRefinementIterations = maximumInsertions.value_or(settings.maxRefinementIterations);
    return settings;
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

/// The whole of @p value as a Number; nullopt when any of it is not.
template <typename Number>
std::optional<Number> parseNumber(const std::string& value)
{
    Number number{};
    auto end = value.data() + value.size();
    auto [last, error] = std::from_chars(value.data(), end, number);
    if (error != std::errc() || last != end) return std::nullopt;
    return number;
}

} // namespace
