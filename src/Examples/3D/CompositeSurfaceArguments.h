#pragma once

#include "Topology/CompositeTopologyBuilder.h"

#include <optional>
#include <ostream>
#include <string>
#include <vector>

namespace Meshing
{
struct BoundaryDefectReport3D;
} // namespace Meshing

/**
 * @brief The --composite option shared by the STEP examples.
 *
 * `--composite <id>=<face>,<face>,...` names a group of CAD faces the mesh
 * treats as one surface (see CompositeTopologyBuilder). It may be repeated.
 */
class CompositeSurfaceArguments
{
public:
    /// The composites named by @p arguments (the command line after the STEP
    /// file); nullopt when an argument is not a well-formed --composite.
    static std::optional<std::vector<Topology3D::CompositeSurface>> parse(const std::vector<std::string>& arguments);

    /// Writes `composite <id>: <n> boundary defects` for each composite.
    static void printDefects(std::ostream& stream,
                             const std::vector<Topology3D::CompositeSurface>& composites,
                             const Meshing::BoundaryDefectReport3D& report);
};
