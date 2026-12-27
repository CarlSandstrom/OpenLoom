#pragma once

#include "Meshing/Connectivity/FaceKey.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "Topology/CompositeSurfaceCollection.h"

#include <optional>
#include <string>
#include <unordered_set>
#include <utility>

namespace Meshing
{
class MeshData3D;
struct RestrictedFacet;
} // namespace Meshing

namespace Meshing
{

/**
 * @brief CGAL Mesh_3's facet criteria, in its order, for the CGAL-style
 * refinement path (SurfaceDelaunayRefiner):
 *
 *  0. shape -- sin^2 of the smallest angle below sin^2(minAngleDegrees);
 *  1. size -- the surface Delaunay ball's weighted radius above half of
 *     maximumElementSize, when that is set;
 *  2. distance -- the facet's weighted circumcenter further than
 *     chordDeviationTolerance from its surface Delaunay ball centre;
 *  3. same patch -- two surface-interior vertices on different surfaces
 *     (curve and corner vertices are ignored, as in CGAL's
 *     Facet_on_same_surface_criterion). Members of one composite surface
 *     count as the same surface.
 *
 * Shape and distance are waived next to protecting balls (protectionExemption,
 * CGAL's Facet_criterion_visitor_with_features). Size is not: CGAL bounds the
 * unweighted radius and has to waive it there, but the weighted radius already
 * leaves out what lies inside the balls. Bounding it also ends refinement: a
 * facet's centre is outside every ball and further than the bound from every
 * unweighted node.
 */
class SurfaceFacetCriteria
{
public:
    /// In the order they are checked.
    enum Criterion : int
    {
        SHAPE_CRITERION,
        SIZE_CRITERION,
        DISTANCE_CRITERION,
        SAME_PATCH_CRITERION
    };

    /// The first failing criterion's index, then its quality; smaller is
    /// worse, so this orders CGAL's facet queue.
    using Badness = std::pair<int, double>;

    SurfaceFacetCriteria(const SurfaceMesh3DQualitySettings& settings,
                         std::unordered_set<std::string> surfaceIds,
                         Topology3D::CompositeSurfaceCollection composites = {});

    /// nullopt when the facet satisfies every criterion.
    std::optional<Badness> findBadness(const FaceKey& face,
                                       const RestrictedFacet& facet,
                                       const MeshData3D& meshData) const;

    /// Whether the facet fails the size criterion, whatever else it fails.
    bool isTooLarge(const FaceKey& face, const RestrictedFacet& facet, const MeshData3D& meshData) const;

private:
    double minimumAngleDegrees_;
    double radiusBound_; // infinity when no element size is set
    double distanceBound_;
    std::unordered_set<std::string> surfaceIds_;
    Topology3D::CompositeSurfaceCollection composites_;
};

} // namespace Meshing
