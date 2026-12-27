#pragma once

#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "Topology/CompositeTopologyBuilder.h"

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

/**
 * @brief The command-line options shared by the 3D examples.
 *
 *  - `--composite <id>=<face>,<face>,...` names a group of CAD faces the mesh
 *    treats as one surface (see CompositeTopologyBuilder). It may be repeated.
 *  - `--minimum-feature-width <width>` sets
 *    SurfaceMesh3DQualitySettings::minimumFeatureWidth.
 *  - `--maximum-element-size <size>` sets maximumElementSize,
 *    `--chord-tolerance <distance>` chordDeviationTolerance and
 *    `--maximum-insertions <count>` maxRefinementIterations.
 *
 * Whether a number is in range is for the mesher to say.
 */
struct MeshingOptions
{
    /// The options that set the mesh quality, for an example without --composite.
    static constexpr const char* QUALITY_USAGE =
        "[--minimum-feature-width <width>] [--maximum-element-size <size>] [--chord-tolerance <distance>] "
        "[--maximum-insertions <count>]";
    static constexpr const char* COMPOSITE_USAGE = "[--composite <id>=<face>,<face>,...]...";

    std::vector<Topology3D::CompositeSurface> composites;
    std::optional<double> minimumFeatureWidth;
    std::optional<double> maximumElementSize;
    std::optional<double> chordTolerance;
    std::optional<std::size_t> maximumInsertions;

    /// The options named by @p arguments (the command line after the
    /// example's own arguments); nullopt when an argument is not one of them
    /// or its value is malformed.
    static std::optional<MeshingOptions> parse(const std::vector<std::string>& arguments);

    /// The default settings with the options given applied.
    Meshing::SurfaceMesh3DQualitySettings qualitySettings() const;
};
