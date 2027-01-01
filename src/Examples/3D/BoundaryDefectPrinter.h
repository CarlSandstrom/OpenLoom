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
    /// Writes `Boundary defects: <n>`, followed by
    /// ` (<m> below the minimum feature width)` when m is above 0.
    static void printDefectCount(std::ostream& stream, const Meshing::BoundaryDefectReport3D& report);

    /// Writes `composite <id>: <n> boundary defects` for each composite.
    static void printCompositeDefectCounts(std::ostream& stream,
                                           const std::vector<Topology3D::CompositeSurface>& composites,
                                           const Meshing::BoundaryDefectReport3D& report);

    /// Writes `narrow surface <id>: width <w>, between <point> and <point>`
    /// for each surface the report lists as narrow.
    static void printNarrowSurfaces(std::ostream& stream, const Meshing::BoundaryDefectReport3D& report);

    /// Writes `unmeshed surface <id>` for each surface without triangles.
    static void printUnmeshedSurfaces(std::ostream& stream, const Meshing::BoundaryDefectReport3D& report);

    /// Writes `automatic composite <id>: <surface>, <surface>, ...` for each
    /// composite the mesher built or extended to absorb narrow surfaces.
    static void printAutomaticComposites(std::ostream& stream, const Meshing::BoundaryDefectReport3D& report);

    /// Writes `removed slit: <surface>, <surface>` for each slit the mesher
    /// closed before meshing.
    static void printRemovedSlits(std::ostream& stream, const Meshing::BoundaryDefectReport3D& report);
};
