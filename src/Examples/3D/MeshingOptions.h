#pragma once

#include "Topology/CompositeTopologyBuilder.h"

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
 */
struct MeshingOptions
{
    static constexpr const char* USAGE = "[--composite <id>=<face>,<face>,...]... [--minimum-feature-width <width>]";

    std::vector<Topology3D::CompositeSurface> composites;
    std::optional<double> minimumFeatureWidth;

    /// The options named by @p arguments (the command line after the
    /// example's own arguments); nullopt when an argument is not one of them
    /// or its value is malformed.
    static std::optional<MeshingOptions> parse(const std::vector<std::string>& arguments);
};
