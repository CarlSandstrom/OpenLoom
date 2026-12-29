#pragma once

#include "Common/Types.h"
#include "Meshing/Connectivity/FaceKey.h"
#include "Meshing/Core/3D/RCDT/RestrictedFaceTypes.h"
#include "Meshing/Core/3D/RCDT/SurfaceFacetCriteria.h"
#include "Meshing/Core/3D/RCDT/WeightedDualRestriction.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"

#include <cstddef>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace Topology3D
{
class Topology3D;
} // namespace Topology3D

namespace Meshing
{
class MeshingContext3D;
} // namespace Meshing

namespace Meshing
{

/**
 * @brief Surface refinement as CGAL Mesh_3 does it (Refine_facets_3), on the
 * weighted tetrahedralization RCDTMesher seeds. When meshing a
 * volume, TetrahedronDelaunayRefiner drives it as the level above its own.
 *
 * The pieces only work together: each was measured to fail when
 * ported one at a time into the earlier refiner:
 *
 *  - Restriction by the weighted dual edge alone (WeightedDualRestriction).
 *  - The facet criteria (SurfaceFacetCriteria).
 *  - Worst facet first: ordered by the first criterion that fails, then by
 *    how badly.
 *  - The refinement point is the facet's surface Delaunay ball centre.
 *  - A point is not inserted when neither tetrahedron beside the facet
 *    conflicts with it, or when an existing vertex hides it (it lies in that
 *    vertex's protecting ball) or coincides with it. No size floor or
 *    proximity guard; protection is fixed after seeding and curves are never
 *    split.
 *  - No post-processing: the restricted facets are the surface.
 *
 * Terminates on an empty queue or after maxRefinementIterations insertions.
 *
 * While MeshSnapshotWriter is enabled it receives snapshots as refinement
 * proceeds; that never changes what the refiner does.
 */
class SurfaceDelaunayRefiner
{
public:
    SurfaceDelaunayRefiner(MeshingContext3D& context,
                           const Topology3D::Topology3D& topology,
                           const SurfaceMesh3DQualitySettings& settings,
                           double minimumEdgeLength);
    ~SurfaceDelaunayRefiner();
    SurfaceDelaunayRefiner(const SurfaceDelaunayRefiner&) = delete;
    SurfaceDelaunayRefiner& operator=(const SurfaceDelaunayRefiner&) = delete;

    /// Classifies every face, then refines until no facet is bad.
    void refine();

    /// Refines until no facet is bad, after refine() has run: the facet level
    /// catching up after TetrahedronDelaunayRefiner inserts a point.
    void refineQueued();

    /// Inserts facet's surface Delaunay ball centre unless CGAL's refusals
    /// apply, in which case the facet is dropped. True if a point was
    /// inserted. Also used for a facet that is not bad but encroached.
    bool refineFacet(const FaceKey& face);

    /// Inserts point into its conflict region and reclassifies every face the
    /// insertion created or destroyed.
    void insert(const Point3D& point, std::vector<ElementId> conflictRegion, std::vector<std::string> geometryIds);

    /// A restricted facet among the conflict region's faces whose surface
    /// Delaunay ball contains point: CGAL's encroachment, which makes the
    /// tetrahedron level refine that facet instead of inserting point. Every
    /// restricted facet the insertion would destroy is encroached.
    std::optional<FaceKey> findEncroachedFacet(const Point3D& point,
                                               const std::vector<ElementId>& conflictRegion) const;

    bool hasReachedInsertionCap() const;

    /// Whether a facet still waiting to be refined exceeds maximumElementSize.
    /// Facets refinement could not split are not waiting.
    bool hasTooLargeFacet() const;

    /// The restricted facets, each against the surface it was restricted to.
    RestrictedFaceMap getRestrictedFaces() const;

    std::size_t getInsertionCount() const { return insertionCount_; }

    /// The restriction test the refiner classifies faces with.
    const WeightedDualRestriction& getRestriction() const { return restriction_; }

    /// Writes the current restricted facets as a snapshot labelled label. Does
    /// nothing unless MeshSnapshotWriter is enabled; read-only on the mesh.
    void writeSnapshot(const std::string& label) const;

    /// Facets whose refinement point did not conflict with either of their
    /// tetrahedra, left as they are (see the class doc).
    std::size_t getDroppedCount() const { return droppedFaces_.size(); }

private:
    using Badness = SurfaceFacetCriteria::Badness;

    MeshingContext3D* context_;
    const Topology3D::Topology3D* topology_;
    SurfaceMesh3DQualitySettings settings_;
    WeightedDualRestriction restriction_;
    SurfaceFacetCriteria criteria_;

    /// Rebuilt after every insertion; the tetrahedralization changes under it.

    std::unordered_map<FaceKey, RestrictedFacet, FaceKeyHash> facets_;
    std::unordered_map<FaceKey, Badness, FaceKeyHash> badness_;
    std::set<std::pair<Badness, FaceKey>> queue_;
    std::unordered_set<FaceKey, FaceKeyHash> droppedFaces_;
    std::size_t insertionCount_ = 0; // facet and tetrahedron insertions alike

    void classifyAllFaces();
    /// The restricted facet face is now, or nullopt when it is not restricted.
    std::optional<RestrictedFacet> classify(const FaceKey& face) const;
    /// Replaces everything stored for face, queueing the facet if it is bad.
    void replaceClassification(const FaceKey& face, const std::optional<RestrictedFacet>& facet);
    void forget(const FaceKey& face);
    void drop(const FaceKey& face);
    bool refineWorst();
};

} // namespace Meshing
