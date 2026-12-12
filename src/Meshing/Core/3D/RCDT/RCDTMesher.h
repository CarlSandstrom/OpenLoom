#pragma once

#include "Geometry/3D/Base/DiscretizationSettings3D.h"
#include "Meshing/Core/3D/General/SizingFieldBuilder3D.h"
#include "Meshing/Core/3D/RCDT/RestrictedFaceTypes.h"
#include "Meshing/Data/3D/BoundaryDefectReport3D.h"
#include "Meshing/Data/3D/SurfaceMesh3D.h"
#include "Meshing/Data/3D/SurfaceMesh3DQualitySettings.h"
#include "Meshing/Data/3D/VolumeMesh3D.h"
#include "Meshing/Interfaces/3D/ISurfaceMesher3D.h"
#include "Meshing/Interfaces/3D/IVolumeMesher3D.h"
#include "Topology/Topology3D.h"

#include <memory>
#include <optional>
#include <vector>

namespace Geometry3D
{
class GeometryCollection3D;
} // namespace Geometry3D

namespace Meshing
{

class MeshingContext3D;
struct DiscretizationResult3D;

/**
 * @brief Ambient-space RCDT mesher: implements both ISurfaceMesher3D and
 * IVolumeMesher3D on one pipeline, CGAL Mesh_3's design (OPE-186): a weighted
 * ambient tetrahedralization seeded with protecting balls
 * (ProtectingBallPlacer), facet refinement (SurfaceDelaunayRefiner) and, for a
 * volume, tetrahedron refinement below it (TetrahedronDelaunayRefiner).
 * meshSurface() and meshVolume() differ only in that level, in the
 * closed-boundary check a volume needs, and in their final extraction step.
 *
 * Each call builds its mesh from scratch and keeps the result, readable
 * through getSurfaceMesh() / getVolumeMesh() until the next call.
 */
class RCDTMesher : public ISurfaceMesher3D, public IVolumeMesher3D
{
public:
    /// sizingFieldSettings, when set, bounds boundary-discretization segment
    /// length by h(x) in addition to the tangent-angle criterion -- see
    /// BoundaryDiscretizer3D's class comment for why the angle criterion
    /// alone cannot bound length. Off by default.
    RCDTMesher(const Geometry3D::GeometryCollection3D& geometry,
               const Topology3D::Topology3D& topology,
               Geometry3D::DiscretizationSettings3D discretizationSettings = {},
               SurfaceMesh3DQualitySettings qualitySettings = {},
               std::optional<SizingFieldSettings3D> sizingFieldSettings = std::nullopt);

    RCDTMesher(const RCDTMesher&) = delete;
    RCDTMesher& operator=(const RCDTMesher&) = delete;

    void meshSurface() override;
    void meshVolume() override;

    const SurfaceMesh3D* getSurfaceMesh() const override;
    const VolumeMesh3D* getVolumeMesh() const override;
    /// After meshVolume(), node IDs refer to the volume mesh, not to
    /// getSurfaceMesh()'s numbering.
    const BoundaryDefectReport3D* getBoundaryDefects() const override;

private:
    const Geometry3D::GeometryCollection3D* geometry_;
    const Topology3D::Topology3D* topology_;
    Geometry3D::DiscretizationSettings3D discretizationSettings_;
    SurfaceMesh3DQualitySettings qualitySettings_;
    std::optional<SizingFieldSettings3D> sizingFieldSettings_;
    std::unique_ptr<SurfaceMesh3D> surfaceMesh_;
    std::unique_ptr<VolumeMesh3D> volumeMesh_;
    std::unique_ptr<BoundaryDefectReport3D> boundaryDefects_;
    /// The caller's topology with the narrow surfaces merged into composites;
    /// unset when the run merged nothing.
    std::optional<Topology3D::Topology3D> compositeTopology_;

    /// The topology the run meshes: compositeTopology_ if set, otherwise the
    /// caller's.
    const Topology3D::Topology3D& meshedTopology() const;

    /// The sizes prepareBoundary() resolves from the settings and the boundary
    /// discretization.
    struct ResolvedSizes
    {
        double minimumEdgeLength;
        double minimumFeatureWidth;
        double minimumBallSize;
    };

    /// The boundary a run meshes, as prepareBoundary() leaves it.
    struct PreparedBoundary
    {
        std::unique_ptr<DiscretizationResult3D> discretization;
        ResolvedSizes sizes;
        std::vector<NarrowSurface3D> narrowSurfaces;
        std::vector<AutomaticComposite3D> automaticComposites;
    };

    /// Discretizes the boundary, resolves the size floor (qualitySettings_'s
    /// if set, otherwise MinimumEdgeLengthEstimator's), the minimum feature
    /// width and the protecting balls' floor that goes with it, and finds the
    /// surfaces narrower than that width. When compositeNarrowSurfaces merges
    /// any of them, it sets compositeTopology_ and discretizes again on it;
    /// the sizes stay those of the first discretization.
    PreparedBoundary prepareBoundary();

    /// The sizing field on topology when sizingFieldSettings_ is set.
    std::optional<SizingField3D> buildSizingField(const Topology3D::Topology3D& topology) const;

    /// Places the protecting balls on the discretized boundary, none smaller
    /// than minimumBallSize, and seeds the weighted ambient tetrahedralization
    /// with them and their curve segments.
    void buildInitialTriangulation(MeshingContext3D& context,
                                   DiscretizationResult3D& discretization,
                                   double minimumBallSize) const;

    /// Removes the ambient tetrahedra, then extracts and smooths the surface
    /// mesh into surfaceMesh_, writing a "smoothed" snapshot when smoothing ran.
    /// meshingVolume keeps smoothing from inverting tetrahedra. Returns the
    /// surface mesh's node renumbering (see UnreferencedNodeRemover).
    std::vector<NodeId> buildSurfaceMesh(MeshingContext3D& context,
                                         const RestrictedFaceMap& restrictedFaces,
                                         bool meshingVolume);
};

} // namespace Meshing
