#pragma once

#include "Common/Types.h"

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace Meshing
{

/// How an edge of a mesher's boundary departs from the coverage the CAD
/// topology calls for there.
enum class BoundaryDefectKind3D
{
    /// Fewer incident triangles than expected: a hole in the surface.
    MissingFace,
    /// More incident triangles than expected: the same piece of surface
    /// covered twice.
    ExcessFace,
    /// The expected number of triangles, but on the wrong surfaces.
    SurfaceMismatch,
    /// Two triangles on the edge folded flat onto each other, so they
    /// overlap. RCDTMesher::meshSurface() refuses a mesh with one.
    FoldedFaces
};

/// One boundary edge whose incident triangles do not match the CAD topology.
struct BoundaryDefect3D
{
    BoundaryDefectKind3D kind = BoundaryDefectKind3D::MissingFace;

    /// The surface the edge is short of a triangle on when one is missing,
    /// the surface of one of the two triangles for a fold, otherwise the
    /// surface carrying the excess.
    std::string surfaceId;

    std::array<Point3D, 2> endpoints;

    /// A node of the edge is a protecting ball held at the minimum size
    /// because a surface sharing no corner with it is closer than that size
    /// allows, so the defect sits at a feature narrower than
    /// SurfaceMesh3DQualitySettings::minimumFeatureWidth. Only that case is
    /// flagged: a defect at a sub-width feature with neither node on such a
    /// ball, or at two curves closer than the width, is not.
    bool belowMinimumFeatureWidth = false;

    /// The edge's nodes in the numbering of the mesh the run produced; unset
    /// when the run produced no mesh.
    std::optional<std::array<NodeId, 2>> nodeIds;
};

/// A surface narrower than the mesh can resolve
/// (SurfaceMesh3DQualitySettings::minimumFeatureWidth): two of its boundary
/// curves come closer than that width. Not every defect on a narrow surface
/// carries BoundaryDefect3D::belowMinimumFeatureWidth; see there.
struct NarrowSurface3D
{
    /// The surface's id, or its composite's id when it belongs to one.
    std::string surfaceId;

    /// The smallest distance between two different boundary curves of the
    /// surface, away from the corners they share.
    double width = 0.0;

    /// The two points, one on each curve, that are width apart.
    std::array<Point3D, 2> points;
};

/// A composite surface the mesher built or extended to absorb narrow
/// surfaces (SurfaceMesh3DQualitySettings::compositeNarrowSurfaces). The same
/// shape as Topology3D::CompositeSurface, kept separate so Meshing/Data does
/// not depend on Topology/.
struct AutomaticComposite3D
{
    /// The caller composite it extends, or auto_<smallest narrow id in it>.
    std::string id;

    /// The CAD surfaces it holds.
    std::vector<std::string> surfaceIds;
};

/// Two identical CAD surfaces that lay on each other, facing opposite ways, and
/// were left out of the mesh (SurfaceMesh3DQualitySettings::removeSlits).
struct RemovedSlit3D
{
    std::array<std::string, 2> surfaceIds;
};

/**
 * @brief The boundary defects a 3D mesher found in the mesh it built.
 *
 * See ISurfaceMesher3D::getBoundaryDefects() and
 * IVolumeMesher3D::getBoundaryDefects().
 */
struct BoundaryDefectReport3D
{
    std::vector<BoundaryDefect3D> defects;

    /// The surfaces the mesh has no triangle on, by composite id, sorted. Such
    /// a surface leaves entries in defects only where a meshed neighbour
    /// shares a curve with it.
    std::vector<std::string> unmeshedSurfaceIds;

    /// The surfaces narrower than the mesh can resolve and left unmerged. They
    /// are reported, not refused: the defects they cause are among the
    /// defects above.
    std::vector<NarrowSurface3D> narrowSurfaces;

    /// The composites built or extended to absorb narrow surfaces.
    std::vector<AutomaticComposite3D> automaticComposites;

    /// The slits closed before meshing. Their surfaces are in neither of the
    /// lists above.
    std::vector<RemovedSlit3D> removedSlits;

    /// Whether every surface is meshed without a defect. Narrow surfaces,
    /// automatic composites and removed slits do not count against it.
    bool isClean() const { return defects.empty() && unmeshedSurfaceIds.empty(); }
};

} // namespace Meshing
