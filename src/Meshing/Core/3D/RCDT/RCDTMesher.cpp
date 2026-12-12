#include "Meshing/Core/3D/RCDT/RCDTMesher.h"

#include "Common/Exceptions/MeshException.h"
#include "Export/VtkGrid.h"
#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Meshing/Core/3D/General/BoundaryDiscretizer3D.h"
#include "Meshing/Core/3D/General/MeshOperations3D.h"
#include "Meshing/Core/3D/General/MeshSnapshotWriter.h"
#include "Meshing/Core/3D/General/MeshingContext3D.h"
#include "Meshing/Core/3D/General/NarrowSurfaceFinder.h"
#include "Meshing/Core/3D/General/SizingField3D.h"
#include "Meshing/Core/3D/General/SurfaceMeshSmoother.h"
#include "Meshing/Core/3D/General/UnreferencedNodeRemover.h"
#include "Meshing/Core/3D/RCDT/AmbientTetrahedronRemover.h"
#include "Meshing/Core/3D/RCDT/BoundaryDefectReporter.h"
#include "Meshing/Core/3D/RCDT/CurveSegmentBuilder.h"
#include "Meshing/Core/3D/RCDT/MinimumEdgeLengthEstimator.h"
#include "Meshing/Core/3D/RCDT/ProtectingBallPlacer.h"
#include "Meshing/Core/3D/RCDT/RCDTMeshExtractor.h"
#include "Meshing/Core/3D/RCDT/SliverExuder.h"
#include "Meshing/Core/3D/RCDT/SnapshotGridBuilder.h"
#include "Meshing/Core/3D/RCDT/SurfaceDelaunayRefiner.h"
#include "Meshing/Core/3D/RCDT/TetrahedronDelaunayRefiner.h"
#include "Meshing/Core/3D/Volume/Delaunay3D.h"
#include "Meshing/Data/3D/DiscretizationResult3D.h"
#include "Meshing/Data/3D/MeshData3D.h"
#include "Meshing/Data/3D/MeshMutator3D.h"
#include "Meshing/Data/CurveSegmentManager.h"
#include "Topology/Topology3D.h"
#include "spdlog/spdlog.h"

#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace Meshing
{

namespace
{
double resolveMinimumEdgeLength(const SurfaceMesh3DQualitySettings& qualitySettings,
                                const std::optional<SizingField3D>& sizingField,
                                const std::vector<Point3D>& points);
/// The narrowest feature the mesh resolves, and the protecting balls' floor
/// that goes with it.
struct MinimumSizes
{
    double featureWidth;
    double ballSize;
};

MinimumSizes resolveMinimumSizes(const SurfaceMesh3DQualitySettings& qualitySettings,
                                 const std::vector<Point3D>& points);
std::vector<NarrowSurface3D> findNarrowSurfaces(const Geometry3D::GeometryCollection3D& geometry,
                                                const Topology3D::Topology3D& topology,
                                                double minimumFeatureWidth);
void requirePositiveIfSet(const std::optional<double>& value, const std::string& name);
void buildAmbientTriangulation(MeshingContext3D& context,
                               DiscretizationResult3D& discretizationResult,
                               const Geometry3D::GeometryCollection3D& geometry,
                               const Topology3D::Topology3D& topology,
                               double minimumBallSize,
                               double chordDeviationTolerance);
void smoothSurfaceMesh(MeshingContext3D& context,
                       const Geometry3D::GeometryCollection3D& geometry,
                       const Topology3D::CompositeSurfaceCollection& composites,
                       SurfaceMesh3D& surfaceMesh,
                       size_t iterations,
                       double sliverAngleDegrees,
                       bool meshingVolume);
RestrictedFaceMap refineSurface(MeshingContext3D& context,
                                const Topology3D::Topology3D& topology,
                                const SurfaceMesh3DQualitySettings& qualitySettings,
                                double minimumEdgeLength);
RestrictedFaceMap refineVolume(MeshingContext3D& context,
                               const Topology3D::Topology3D& topology,
                               const SurfaceMesh3DQualitySettings& qualitySettings,
                               double minimumEdgeLength);
void requireClosedBoundary(const BoundaryDefectReport3D& report);
} // namespace

RCDTMesher::RCDTMesher(const Geometry3D::GeometryCollection3D& geometry,
                       const Topology3D::Topology3D& topology,
                       Geometry3D::DiscretizationSettings3D discretizationSettings,
                       SurfaceMesh3DQualitySettings qualitySettings,
                       std::optional<SizingFieldSettings3D> sizingFieldSettings) :
    geometry_(&geometry),
    topology_(&topology),
    discretizationSettings_(std::move(discretizationSettings)),
    qualitySettings_(std::move(qualitySettings)),
    sizingFieldSettings_(std::move(sizingFieldSettings))
{
    // A non-positive floor is not "no floor": SurfaceTessellation builds no cells
    // for a target size <= 0, leaving the crossing test nothing to test against,
    // and protecting balls of no size never settle.
    requirePositiveIfSet(qualitySettings_.minimumEdgeLength, "minimumEdgeLength");
    requirePositiveIfSet(qualitySettings_.minimumFeatureWidth, "minimumFeatureWidth");
}

void RCDTMesher::meshSurface()
{
    surfaceMesh_.reset();
    volumeMesh_.reset();
    boundaryDefects_.reset();

    MeshSnapshotWriter::restartSequence();
    MeshingContext3D context(*geometry_, *topology_);
    auto sizes = buildInitialTriangulation(context);
    auto narrowSurfaces = findNarrowSurfaces(*geometry_, *topology_, sizes.minimumFeatureWidth);
    auto restrictedFaces = refineSurface(context, *topology_, qualitySettings_, sizes.minimumEdgeLength);
    auto defects = BoundaryDefectReporter::audit(restrictedFaces, *topology_, context.getMeshData());
    auto renumbering = buildSurfaceMesh(context, restrictedFaces, false);

    boundaryDefects_ = std::make_unique<BoundaryDefectReport3D>(
        BoundaryDefectReporter::toReport(defects, context.getMeshData(), renumbering));
    boundaryDefects_->narrowSurfaces = std::move(narrowSurfaces);
    BoundaryDefectReporter::logSummary(*boundaryDefects_);
}

void RCDTMesher::meshVolume()
{
    surfaceMesh_.reset();
    volumeMesh_.reset();
    boundaryDefects_.reset();

    MeshSnapshotWriter::restartSequence();
    MeshingContext3D context(*geometry_, *topology_);
    auto sizes = buildInitialTriangulation(context);
    auto narrowSurfaces = findNarrowSurfaces(*geometry_, *topology_, sizes.minimumFeatureWidth);
    auto restrictedFaces = refineVolume(context, *topology_, qualitySettings_, sizes.minimumEdgeLength);

    // Meshing step 7, first part: the closed-boundary check. The report is kept
    // even when it refuses, so a caller can see where the holes are.
    auto defects = BoundaryDefectReporter::audit(restrictedFaces, *topology_, context.getMeshData());
    boundaryDefects_ = std::make_unique<BoundaryDefectReport3D>(
        BoundaryDefectReporter::toReport(defects, context.getMeshData()));
    boundaryDefects_->narrowSurfaces = std::move(narrowSurfaces);
    BoundaryDefectReporter::logSummary(*boundaryDefects_);
    requireClosedBoundary(*boundaryDefects_);

    buildSurfaceMesh(context, restrictedFaces, true);

    // Smoothing has already synced its positions back into the live mesh that
    // extractVolumeMesh() reads.
    volumeMesh_ = std::make_unique<VolumeMesh3D>(
        RCDTMeshExtractor::extractVolumeMesh(context.getMeshData(), restrictedFaces, *topology_));
    volumeMesh_->boundaryFaceTriangleIds =
        topology_->getCompositeSurfaceCollection().groupByComposite(volumeMesh_->boundaryFaceTriangleIds);
    auto renumbering = UnreferencedNodeRemover::remove(*volumeMesh_);
    boundaryDefects_->defects = BoundaryDefectReporter::toReport(defects, context.getMeshData(), renumbering).defects;
}

const SurfaceMesh3D* RCDTMesher::getSurfaceMesh() const
{
    return surfaceMesh_.get();
}

const VolumeMesh3D* RCDTMesher::getVolumeMesh() const
{
    return volumeMesh_.get();
}

const BoundaryDefectReport3D* RCDTMesher::getBoundaryDefects() const
{
    return boundaryDefects_.get();
}

std::vector<NodeId> RCDTMesher::buildSurfaceMesh(MeshingContext3D& context,
                                                 const RestrictedFaceMap& restrictedFaces,
                                                 bool meshingVolume)
{
    // Meshing step 7: remove the ambient tetrahedra (for a volume, meshVolume() has
    // already checked that the boundary is closed).
    AmbientTetrahedronRemover::remove(context, restrictedFaces);

    // Meshing step 8: extract the surface mesh
    surfaceMesh_ = std::make_unique<SurfaceMesh3D>(
        RCDTMeshExtractor::extractSurfaceMesh(context.getMeshData(), restrictedFaces, *topology_));
    // Meshing step 9: smooth
    auto& composites = topology_->getCompositeSurfaceCollection();
    smoothSurfaceMesh(context, *geometry_, composites, *surfaceMesh_, qualitySettings_.smoothingIterations,
                      qualitySettings_.sliverDihedralAngleDegrees, meshingVolume);
    // Labels stay real face ids up to here: the smoother projects onto them.
    surfaceMesh_->faceTriangleIds = composites.groupByComposite(surfaceMesh_->faceTriangleIds);
    // Smoothing writes back to the live mesh by node ID, so the output is only
    // renumbered once it is done.
    auto renumbering = UnreferencedNodeRemover::remove(*surfaceMesh_);
    if (qualitySettings_.smoothingIterations > 0 && MeshSnapshotWriter::isEnabled())
        MeshSnapshotWriter::write("smoothed", SnapshotGridBuilder::fromSurfaceMesh(*surfaceMesh_));
    return renumbering;
}

RCDTMesher::ResolvedSizes RCDTMesher::buildInitialTriangulation(MeshingContext3D& context) const
{
    spdlog::info("RCDTMesher::buildInitialTriangulation: discretizing boundary ({} surface samples/direction)",
                 discretizationSettings_.getNumberOfSamplesPerSurfaceDirection());

    // Kept, so the size floor reads the same h(x) the discretization did.
    std::optional<SizingField3D> sizingField;
    if (sizingFieldSettings_.has_value())
    {
        sizingField = SizingFieldBuilder3D::build(*geometry_, *topology_, sizingFieldSettings_.value());
    }

    // Meshing step 1: sample the corners and curves (doc/Meshing_Walkthrough.md)
    auto discretizationResult = BoundaryDiscretizer3D::discretize(*geometry_, *topology_, discretizationSettings_, sizingField);

    spdlog::info("RCDTMesher::buildInitialTriangulation: {} points after discretization", discretizationResult->points.size());

    double minimumEdgeLength = resolveMinimumEdgeLength(qualitySettings_, sizingField, discretizationResult->points);
    spdlog::info("RCDTMesher::buildInitialTriangulation: minimum edge length = {}", minimumEdgeLength);

    auto minimumSizes = resolveMinimumSizes(qualitySettings_, discretizationResult->points);
    buildAmbientTriangulation(context, *discretizationResult, *geometry_, *topology_, minimumSizes.ballSize,
                              qualitySettings_.chordDeviationTolerance);

    return {minimumEdgeLength, minimumSizes.featureWidth};
}

namespace
{

// The size floor: SurfaceTessellation's cell size in WeightedDualRestriction.
double resolveMinimumEdgeLength(const SurfaceMesh3DQualitySettings& qualitySettings,
                                const std::optional<SizingField3D>& sizingField,
                                const std::vector<Point3D>& points)
{
    if (qualitySettings.minimumEdgeLength) return *qualitySettings.minimumEdgeLength;
    if (sizingField) return MinimumEdgeLengthEstimator::fromSizingField(*sizingField);
    return MinimumEdgeLengthEstimator::fromPointSpacing(points);
}

// No protecting ball is smaller than the floor, and two balls shrink to their
// distance / DISTANCE_DIVISOR, so a feature narrower than DISTANCE_DIVISOR
// floors cannot be resolved. Without a feature width, the width is derived
// from the default floor rather than the floor from a width.
MinimumSizes resolveMinimumSizes(const SurfaceMesh3DQualitySettings& qualitySettings,
                                 const std::vector<Point3D>& points)
{
    if (qualitySettings.minimumFeatureWidth)
    {
        auto width = *qualitySettings.minimumFeatureWidth;
        return {width, width / ProtectingBallPlacer::DISTANCE_DIVISOR};
    }
    auto minimumBallSize = ProtectingBallPlacer::defaultMinimumSize(points);
    return {ProtectingBallPlacer::DISTANCE_DIVISOR * minimumBallSize, minimumBallSize};
}

std::vector<NarrowSurface3D> findNarrowSurfaces(const Geometry3D::GeometryCollection3D& geometry,
                                                const Topology3D::Topology3D& topology,
                                                double minimumFeatureWidth)
{
    auto start = std::chrono::steady_clock::now();
    auto narrowSurfaces = NarrowSurfaceFinder::find(geometry, topology, minimumFeatureWidth);
    auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    spdlog::info("RCDTMesher: {} surfaces narrower than the minimum feature width {}, found in {:.3f} s",
                 narrowSurfaces.size(), minimumFeatureWidth, elapsed);
    for (auto& narrowSurface : narrowSurfaces)
    {
        auto& points = narrowSurface.points;
        spdlog::warn("RCDTMesher: surface {} is {} wide, between ({}, {}, {}) and ({}, {}, {}): narrower than the "
                     "minimum feature width {}, the mesh may not resolve it",
                     narrowSurface.surfaceId, narrowSurface.width, points[0].x(), points[0].y(), points[0].z(),
                     points[1].x(), points[1].y(), points[1].z(), minimumFeatureWidth);
    }
    return narrowSurfaces;
}

void requirePositiveIfSet(const std::optional<double>& value, const std::string& name)
{
    if (!value || (*value > 0.0 && std::isfinite(*value))) return;
    OPENLOOM_THROW_MESH(INVALID_OPERATION, "RCDTMesher: " + name +
                                               " must be finite and strictly positive when set; "
                                               "leave it unset to derive it from the geometry");
}

// Boissonnat-Oudot protecting balls: corner and curve points enter the initial
// triangulation as weighted points, so every crease appears as an edge chain.
void buildAmbientTriangulation(MeshingContext3D& context,
                               DiscretizationResult3D& discretizationResult,
                               const Geometry3D::GeometryCollection3D& geometry,
                               const Topology3D::Topology3D& topology,
                               double minimumBallSize,
                               double chordDeviationTolerance)
{
    // Meshing step 2: place the protecting balls
    auto pointWeights =
        ProtectingBallPlacer::place(discretizationResult, topology, geometry, minimumBallSize, chordDeviationTolerance);

    // Meshing step 3: build the weighted Delaunay tetrahedralization, then record the curve segments
    auto& meshData = context.getMeshData();
    auto delaunayResult = Delaunay3D::triangulate(context.getOperations(),
                                                  discretizationResult.points,
                                                  discretizationResult.geometryIds,
                                                  pointWeights);

    spdlog::info("RCDTMesher::buildInitialTriangulation: Delaunay3D produced {} nodes, {} elements",
                 meshData.getNodeCount(), meshData.getElementCount());

    context.getMutator().setCurveSegmentManager(
        CurveSegmentBuilder::build(topology, geometry, discretizationResult,
                                   delaunayResult.pointIndexToNodeIdMap));

    spdlog::info("RCDTMesher::buildInitialTriangulation: {} curve segments added",
                 meshData.getCurveSegmentManager().size());
}

// Smoothing only moves the SurfaceMesh3D copy, but extractVolumeMesh() reads the
// live MeshData3D, so the smoothed positions are synced back.
void synchronizeNodePositions(MeshingContext3D& context, const SurfaceMesh3D& surfaceMesh)
{
    auto& mutator = context.getMutator();
    for (size_t nodeIndex = 0; nodeIndex < surfaceMesh.nodes.size(); ++nodeIndex)
    {
        NodeId nodeId{nodeIndex};
        if (context.getMeshData().getNode(nodeId)) mutator.moveNode(nodeId, surfaceMesh.nodes[nodeIndex]);
    }
}

void smoothSurfaceMesh(MeshingContext3D& context,
                       const Geometry3D::GeometryCollection3D& geometry,
                       const Topology3D::CompositeSurfaceCollection& composites,
                       SurfaceMesh3D& surfaceMesh,
                       size_t iterations,
                       double sliverAngleDegrees,
                       bool meshingVolume)
{
    if (iterations == 0) return;

    spdlog::info("RCDTMesher: smoothing surface mesh ({} iterations)", iterations);
    // In volume mode smoothing must not turn the solid's tetrahedra inside out.
    std::vector<std::array<NodeId, 4>> tetrahedra;
    if (meshingVolume) tetrahedra = RCDTMeshExtractor::extractTetrahedra(context.getMeshData());
    SurfaceMeshSmoother::smooth(geometry, composites, surfaceMesh, iterations, tetrahedra, sliverAngleDegrees);
    synchronizeNodePositions(context, surfaceMesh);
}

RestrictedFaceMap refineSurface(MeshingContext3D& context,
                                const Topology3D::Topology3D& topology,
                                const SurfaceMesh3DQualitySettings& qualitySettings,
                                double minimumEdgeLength)
{
    // Meshing steps 4-5: classify the faces, then refine the bad surface facets
    SurfaceDelaunayRefiner refiner(context, topology, qualitySettings, minimumEdgeLength);
    refiner.refine();
    refiner.writeSnapshot("refined");
    return refiner.getRestrictedFaces();
}

RestrictedFaceMap refineVolume(MeshingContext3D& context,
                               const Topology3D::Topology3D& topology,
                               const SurfaceMesh3DQualitySettings& qualitySettings,
                               double minimumEdgeLength)
{
    // Meshing steps 4-6: classify the faces, then alternate between refining bad
    // surface facets (step 5) and bad interior tetrahedra (step 6)
    TetrahedronDelaunayRefiner refiner(context, topology, qualitySettings, minimumEdgeLength);
    refiner.refine();
    auto restrictedFaces = refiner.getRestrictedFaces();
    SliverExuder(context, refiner.getRestriction(), restrictedFaces, qualitySettings.sliverDihedralAngleDegrees).exude();
    return restrictedFaces;
}

// Only a hole is refused: it lets AmbientTetrahedronRemover's flood fill walk
// into the solid and delete its tetrahedra (OPE-185). An excess or
// surface-mismatched face still separates inside from outside, so those are
// reported to the caller but do not stop the volume mesh.
void requireClosedBoundary(const BoundaryDefectReport3D& report)
{
    auto missingFaceEdges = BoundaryDefectReporter::count(report, BoundaryDefectKind3D::MissingFace);
    if (missingFaceEdges == 0) return;

    OPENLOOM_THROW_MESH(GENERATION_FAILED,
                        "RCDTMesher::meshVolume: the restricted boundary still has holes (" +
                            std::to_string(missingFaceEdges) + " edges missing a face, " +
                            std::to_string(BoundaryDefectReporter::count(report, BoundaryDefectKind3D::ExcessFace)) +
                            " with an excess face, " +
                            std::to_string(
                                BoundaryDefectReporter::count(report, BoundaryDefectKind3D::SurfaceMismatch)) +
                            " surface mismatch), so the solid's interior cannot be separated "
                            "from the ambient tetrahedra; see getBoundaryDefects()");
}

} // namespace

} // namespace Meshing
