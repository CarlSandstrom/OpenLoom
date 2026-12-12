#pragma once

#include "Topology/CompositeTopologyBuilder.h"

#include <ostream>
#include <vector>

namespace Meshing
{
struct BoundaryDefectReport3D;
} // namespace Meshing

/// Prints parts of a mesher's BoundaryDefectReport3D for the 3D examples.
class BoundaryDefectPrinter
{
public:
    /// Writes `composite <id>: <n> boundary defects` for each composite.
    static void printCompositeDefectCounts(std::ostream& stream,
                                           const std::vector<Topology3D::CompositeSurface>& composites,
                                           const Meshing::BoundaryDefectReport3D& report);

    /// Writes `narrow surface <id>: width <w>, between <point> and <point>`
    /// for each surface the report lists as narrow.
    static void printNarrowSurfaces(std::ostream& stream, const Meshing::BoundaryDefectReport3D& report);
};
