#pragma once

#include <cstddef>
#include <optional>

namespace Meshing
{

/**
 * @brief Quality settings for the 3D surface and volume meshers (RCDTMesher).
 * All angle parameters are in degrees.
 */
struct SurfaceMesh3DQualitySettings
{
    /// Minimum interior angle of any triangle, in degrees.
    double minAngleDegrees = 30.0;

    /// Maximum allowed chord height between a flat triangle and the CAD surface,
    /// and between a curve segment and its CAD curve, in model units. Set to 0
    /// to disable chord-deviation checking; must be finite and not negative.
    double chordDeviationTolerance = 0.1;

    /// The longest edge the mesh is meant to have, in model units: it bounds
    /// curve segments, surface triangles and tetrahedra. Refinement bounds an
    /// element's weighted circumscribed ball to half of it, so an edge that
    /// touches a protecting ball may reach about 1.4 times it, and the passes
    /// after refinement do not check it. Curve segments at a corner where two
    /// curves are G1-tangent may also exceed it. It only ever makes the mesh
    /// finer. Meshing fails if maxRefinementIterations is reached while an
    /// element is still too large, or if half of it is below the protecting balls' minimum size (see
    /// minimumFeatureWidth). If set, it must be finite and strictly positive;
    /// if unset, size is not bounded.
    std::optional<double> maximumElementSize;

    /// Laplacian smoothing sweeps applied to the output surface mesh after
    /// refinement (see SurfaceMeshSmoother). Delaunay refinement alone does
    /// not reliably converge to finite element quality on curved surfaces. Set
    /// to 0 to disable.
    std::size_t smoothingIterations = 5;

    /// Floor on a restricted triangle's shortest edge below which it is left
    /// unrefined even if it still fails the quality criteria above. Without
    /// this, a triangle whose ratio sits just past the threshold can have its
    /// circumcenter land within roughly one edge length of its own vertices,
    /// producing an equally bad, slightly smaller sliver next to it every
    /// iteration — a non-terminating cascade.
    /// If unset, RCDTMesher derives it (see MinimumEdgeLengthEstimator); if
    /// set, it must be finite and strictly positive.
    std::optional<double> minimumEdgeLength;

    /// The narrowest feature the mesh is meant to resolve, in model units.
    /// The protecting balls are never placed smaller than this width divided
    /// by ProtectingBallPlacer::DISTANCE_DIVISOR, and a surface narrower than
    /// it is reported (BoundaryDefectReport3D::narrowSurfaces). If unset, the
    /// ball floor is 1e-3 of the model's bounding-box diagonal and the
    /// width is DISTANCE_DIVISOR times that; if set, it must be finite and
    /// strictly positive.
    std::optional<double> minimumFeatureWidth;

    /// Merge each surface narrower than minimumFeatureWidth with the
    /// neighbours it continues flat, as a composite surface, before the
    /// boundary is protected. A surface of negligible width with no flat
    /// neighbour is merged with the flattest neighbour along its long sides,
    /// if it is that narrow all along them and they do not meet at a sharp
    /// fold. NarrowSurfaceGrouper sets the limits.
    /// The CAD geometry is untouched. A narrow surface that fits neither rule
    /// stays as it is and stays reported.
    bool compositeNarrowSurfaces = true;

    /// Mesh as if the model's slits were not there: pairs of identical surfaces
    /// lying on each other, facing opposite ways and closed at one end (see
    /// CoincidentSurfaceFinder). The CAD geometry is untouched. Each one is
    /// reported in BoundaryDefectReport3D::removedSlits. When off, a model
    /// with a slit is refused, as surfaces that lie on each other in any other
    /// way always are.
    bool removeSlits = true;

    /// Maximum allowed tetrahedron circumradius / shortest-edge ratio
    /// (Shewchuk's "B" bound; only guarantees refinement termination for
    /// B > 2.0). Only consumed by RCDTMesher::meshVolume() — the surface-only
    /// path (meshSurface()) never looks at this.
    double tetrahedronCircumradiusToShortestEdgeRatio = 2.5;

    /// Tetrahedra whose smallest dihedral angle is below this, in degrees,
    /// are slivers, which RCDTMesher::meshVolume() exudes after refinement
    /// (SliverExuder). A radius-edge bound cannot remove them. Set to 0 to
    /// disable.
    double sliverDihedralAngleDegrees = 15.0;
    /// Passes of SliverPerturber over the slivers left after exudation, in
    /// RCDTMesher::meshVolume(). It moves their vertices with the mesh
    /// connectivity fixed. Set to 0 to disable.
    std::size_t sliverPerturbationPasses = 10;
    /// Passes of SliverSwapper over the slivers left after perturbation, in
    /// RCDTMesher::meshVolume(). It changes the connectivity of interior
    /// tetrahedra with every node and boundary triangle fixed. Set to 0 to
    /// disable.
    std::size_t sliverSwapPasses = 20;

    /// Maximum number of refinement iterations before the RCDT refiner gives
    /// up. The default is a safety cap for ordinary meshes. Geometries
    /// with acute dihedral angles at feature corners (< 60°) drive a
    /// segment-splitting cascade that terminates correctly via the minimum
    /// edge length floor but requires more iterations. Increase this for
    /// stress tests or geometries with known acute input angles.
    /// Reaching it is a warning, or an error if elements are still larger than
    /// maximumElementSize.
    std::size_t maxRefinementIterations = 50000;
};

} // namespace Meshing
