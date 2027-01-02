#include "Meshing/Core/3D/RCDT/RCDTMesher.h"

#include "Common/Exceptions/MeshException.h"
#include "Export/VtkGrid.h"
#include "Geometry/3D/Base/GeometryCollection3D.h"
#include "Meshing/Core/3D/General/BoundaryDiscretizer3D.h"
#include "Meshing/Core/3D/General/CoincidentSurfaceFinder.h"
#include "Meshing/Core/3D/General/MeshOperations3D.h"
#include "Meshing/Core/3D/General/MeshSnapshotWriter.h"
#include "Meshing/Core/3D/General/MeshingContext3D.h"
#include "Meshing/Core/3D/General/NarrowSurfaceFinder.h"
#include "Meshing/Core/3D/General/NarrowSurfaceGrouper.h"
#include "Meshing/Core/3D/General/SizingField3D.h"
#include "Meshing/Core/3D/General/SliverPerturber.h"
#include "Meshing/Core/3D/General/SliverSwapper.h"
#include "Meshing/Core/3D/General/SurfaceMeshSmoother.h"
#include "Meshing/Core/3D/General/UnreferencedNodeRemover.h"
#include "Meshing/Core/3D/RCDT/AmbientTetrahedronRemover.h"
#include "Meshing/Core/3D/RCDT/BoundaryDefectReporter.h"
#include "Meshing/Core/3D/RCDT/CurveSegmentBuilder.h"
#include "Meshing/Core/3D/RCDT/MinimumEdgeLengthEstimator.h"
#include "Meshing/Core/3D/RCDT/ProtectingBallPlacer.h"
#include "Meshing/Core/3D/RCDT/RCDTMeshExtractor.h"
#include "Meshing/Core/3D/RCDT/RestrictedFaceAudit.h"
#include "Meshing/Core/3D/RCDT/SliverExuder.h"
#include "Meshing/Core/3D/RCDT/SnapshotGridBuilder.h"
#include "Meshing/Core/3D/RCDT/SurfaceDelaunayRefiner.h"
#include "Meshing/Core/3D/RCDT/TetrahedronDelaunayRefiner.h"
#include "Meshing/Core/3D/Volume/Delaunay3D.h"
#include "Meshing/Data/3D/DiscretizationResult3D.h"
#include "Meshing/Data/3D/MeshData3D.h"
#include "Meshing/Data/3D/MeshMutator3D.h"
#include "Meshing/Data/CurveSegmentManager.h"
#include "Topology/CompositeTopologyBuilder.h"
#include "Topology/SlitTopologyBuilder.h"
#include "Topology/Topology3D.h"
#include "spdlog/fmt/ranges.h"
#include "spdlog/spdlog.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace Meshing
{

struct RCDTMesher::PreparedBoundary
{
    /// The caller's topology with its slits removed and narrow surfaces merged
    /// into composites; null when there was neither.
    std::unique_ptr<Topology3D::Topology3D> derivedTopology;
    /// The topology the run meshes: derivedTopology if set, otherwise
    /// the caller's.
    const Topology3D::Topology3D* topology;
    std::unique_ptr<DiscretizationResult3D> discretization;
    double minimumEdgeLength;
    ProtectingBallBounds ballBounds;
    std::vector<NarrowSurface3D> narrowSurfaces;
    std::vector<AutomaticComposite3D> automaticComposites;
    std::vector<RemovedSlit3D> removedSlits;
};

namespace
{
CoincidentSurfaces findCoincidentSurfaces(const Geometry3D::GeometryCollection3D& geometry,
                                          const Topology3D::Topology3D& topology);
void requireOnlyRemovableSlits(const CoincidentSurfaces& coincident, bool removeSlits);
void requireNotOnlySlits(const Topology3D::Topology3D& topology, const std::vector<Topology3D::Slit>& slits);
std::unique_ptr<Topology3D::Topology3D> closeSlits(const Topology3D::Topology3D& topology,
                                                   const std::vector<Topology3D::Slit>& slits);
std::vector<RemovedSlit3D> reportRemovedSlits(const std::vector<Topology3D::Slit>& slits);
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
                                 const Eigen::AlignedBox3d& boundingBox);
std::optional<SizingField3D> buildSizingField(const Geometry3D::GeometryCollection3D& geometry,
                                              const Topology3D::Topology3D& topology,
                                              const std::optional<SizingFieldSettings3D>& sizingFieldSettings);
std::vector<NarrowSurface3D> findNarrowSurfaces(const Geometry3D::GeometryCollection3D& geometry,
                                                const Topology3D::Topology3D& topology,
                                                double minimumFeatureWidth);
void warnNarrowSurfaces(const std::vector<NarrowSurface3D>& narrowSurfaces, double minimumFeatureWidth);
std::vector<AutomaticComposite3D> reportAutomaticComposites(const NarrowSurfaceGrouping& grouping);
void requirePositiveIfSet(const std::optional<double>& value, const std::string& name);
void requireValidChordTolerance(double tolerance);
void requireSizeReached(bool tooLargeElementLeft, const SurfaceMesh3DQualitySettings& qualitySettings);
ProtectingBallBounds resolveBallBounds(const SurfaceMesh3DQualitySettings& qualitySettings, double minimumBallSize);
std::unordered_set<NodeId> toNodeIds(const std::unordered_set<std::size_t>& pointIndices,
                                     const std::map<size_t, NodeId>& pointIndexToNodeIdMap);
std::unordered_set<NodeId> buildInitialTriangulation(MeshingContext3D& context,
                                                     DiscretizationResult3D& discretization,
                                                     const Geometry3D::GeometryCollection3D& geometry,
                                                     const Topology3D::Topology3D& topology,
                                                     const ProtectingBallBounds& ballBounds);
void improveNodePositions(MeshingContext3D& context,
                          const Geometry3D::GeometryCollection3D& geometry,
                          const Topology3D::CompositeSurfaceCollection& composites,
                          SurfaceMesh3D& surfaceMesh,
                          const SurfaceMesh3DQualitySettings& qualitySettings,
                          bool meshingVolume);
RestrictedFaceMap refineSurface(MeshingContext3D& context,
                                const Topology3D::Topology3D& topology,
                                const SurfaceMesh3DQualitySettings& qualitySettings,
                                double minimumEdgeLength);
RestrictedFaceMap refineVolume(MeshingContext3D& context,
                               const Topology3D::Topology3D& topology,
                               const SurfaceMesh3DQualitySettings& qualitySettings,
                               double minimumEdgeLength);
std::unique_ptr<BoundaryDefectReport3D> completeAndLogReport(BoundaryDefectReport3D report,
                                                             std::vector<std::string> unmeshedSurfaceIds,
                                                             std::vector<NarrowSurface3D> narrowSurfaces,
                                                             std::vector<AutomaticComposite3D> automaticComposites,
                                                             std::vector<RemovedSlit3D> removedSlits);
void requireClosedCadShell(const Geometry3D::GeometryCollection3D& geometry, const Topology3D::Topology3D& topology);
void requireNonEmptyBoundary(const RestrictedFaceMap& restrictedFaces);
void requireClosedBoundary(const BoundaryDefectReport3D& report);
void requireNoFoldedFaces(const BoundaryDefectReport3D& report);
void requireEnclosedTetrahedra(const MeshData3D& meshData);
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
    requirePositiveIfSet(qualitySettings_.maximumElementSize, "maximumElementSize");
    requireValidChordTolerance(qualitySettings_.chordDeviationTolerance);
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
    auto boundary = prepareBoundary();
    auto& topology = *boundary.topology;
    MeshingContext3D context(*geometry_, topology);
    auto flooredNodes = buildInitialTriangulation(context, *boundary.discretization, *geometry_, topology,
                                                  boundary.ballBounds);
    auto restrictedFaces = refineSurface(context, topology, qualitySettings_, boundary.minimumEdgeLength);

    // The report is kept even when the run is refused, so a caller can see
    // which surfaces are empty and where the folds are.
    auto defects = BoundaryDefectReporter::audit(restrictedFaces, topology, context.getMeshData());
    boundaryDefects_ = completeAndLogReport(BoundaryDefectReporter::toReport(defects, context.getMeshData(), flooredNodes),
                                            RestrictedFaceAudit::findUnmeshedSurfaces(restrictedFaces, topology),
                                            std::move(boundary.narrowSurfaces),
                                            std::move(boundary.automaticComposites),
                                            std::move(boundary.removedSlits));
    requireNonEmptyBoundary(restrictedFaces);
    requireNoFoldedFaces(*boundaryDefects_);

    auto renumbering = buildSurfaceMesh(context, topology, restrictedFaces, false);
    boundaryDefects_->defects =
        BoundaryDefectReporter::toReport(defects, context.getMeshData(), flooredNodes, renumbering).defects;
}

void RCDTMesher::meshVolume()
{
    surfaceMesh_.reset();
    volumeMesh_.reset();
    boundaryDefects_.reset();

    requireClosedCadShell(*geometry_, *topology_);

    MeshSnapshotWriter::restartSequence();
    auto boundary = prepareBoundary();
    auto& topology = *boundary.topology;
    MeshingContext3D context(*geometry_, topology);
    auto flooredNodes = buildInitialTriangulation(context, *boundary.discretization, *geometry_, topology,
                                                  boundary.ballBounds);
    auto restrictedFaces = refineVolume(context, topology, qualitySettings_, boundary.minimumEdgeLength);

    // Meshing step 7, first part: the boundary checks. The report is kept
    // even when the run is refused, so a caller can see which surfaces are empty
    // and where the holes are.
    auto defects = BoundaryDefectReporter::audit(restrictedFaces, topology, context.getMeshData());
    boundaryDefects_ = completeAndLogReport(BoundaryDefectReporter::toReport(defects, context.getMeshData(), flooredNodes),
                                            RestrictedFaceAudit::findUnmeshedSurfaces(restrictedFaces, topology),
                                            std::move(boundary.narrowSurfaces),
                                            std::move(boundary.automaticComposites),
                                            std::move(boundary.removedSlits));
    requireNonEmptyBoundary(restrictedFaces);
    requireClosedBoundary(*boundaryDefects_);

    buildSurfaceMesh(context, topology, restrictedFaces, true);

    // Smoothing has already synced its positions back into the live mesh that
    // extractVolumeMesh() reads.
    volumeMesh_ = std::make_unique<VolumeMesh3D>(
        RCDTMeshExtractor::extractVolumeMesh(context.getMeshData(), restrictedFaces, topology));
    SliverSwapper::swap(*volumeMesh_, qualitySettings_);
    volumeMesh_->boundaryFaceTriangleIds =
        topology.getCompositeSurfaceCollection().groupByComposite(volumeMesh_->boundaryFaceTriangleIds);
    auto renumbering = UnreferencedNodeRemover::remove(*volumeMesh_);
    boundaryDefects_->defects =
        BoundaryDefectReporter::toReport(defects, context.getMeshData(), flooredNodes, renumbering).defects;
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
                                                 const Topology3D::Topology3D& topology,
                                                 const RestrictedFaceMap& restrictedFaces,
                                                 bool meshingVolume)
{
    // Meshing step 7: remove the ambient tetrahedra (for a volume, meshVolume() has
    // already checked that the boundary is closed).
    AmbientTetrahedronRemover::remove(context, restrictedFaces);
    if (meshingVolume) requireEnclosedTetrahedra(context.getMeshData());

    // Meshing step 8: extract the surface mesh
    surfaceMesh_ = std::make_unique<SurfaceMesh3D>(
        RCDTMeshExtractor::extractSurfaceMesh(context.getMeshData(), restrictedFaces, topology));
    // Meshing step 9: smooth, then perturb the slivers
    auto& composites = topology.getCompositeSurfaceCollection();
    improveNodePositions(context, *geometry_, composites, *surfaceMesh_, qualitySettings_, meshingVolume);
    // Labels stay real face ids up to here: the smoother and the perturber
    // project onto them.
    surfaceMesh_->faceTriangleIds = composites.groupByComposite(surfaceMesh_->faceTriangleIds);
    // Smoothing writes back to the live mesh by node ID, so the output is only
    // renumbered once it is done.
    auto renumbering = UnreferencedNodeRemover::remove(*surfaceMesh_);
    if (qualitySettings_.smoothingIterations > 0 && MeshSnapshotWriter::isEnabled())
        MeshSnapshotWriter::write("smoothed", SnapshotGridBuilder::fromSurfaceMesh(*surfaceMesh_));
    return renumbering;
}

RCDTMesher::PreparedBoundary RCDTMesher::prepareBoundary() const
{
    // First, so contradicting sizes are refused before any work is done.
    auto minimumSizes = resolveMinimumSizes(qualitySettings_, geometry_->getBoundingBox());
    auto ballBounds = resolveBallBounds(qualitySettings_, minimumSizes.ballSize);

    auto coincident = findCoincidentSurfaces(*geometry_, *topology_);
    requireOnlyRemovableSlits(coincident, qualitySettings_.removeSlits);
    requireNotOnlySlits(*topology_, coincident.slits);
    auto withoutSlits = closeSlits(*topology_, coincident.slits);
    auto& topology = withoutSlits ? *withoutSlits : *topology_;

    spdlog::info("RCDTMesher::prepareBoundary: discretizing boundary");

    // Kept, so the size floor reads the same h(x) the discretization did.
    auto sizingField = buildSizingField(*geometry_, topology, sizingFieldSettings_);

    // Meshing step 1: sample the corners and curves (doc/Meshing_Walkthrough.md)
    auto discretization = BoundaryDiscretizer3D::discretize(*geometry_, topology, discretizationSettings_, sizingField);

    spdlog::info("RCDTMesher::prepareBoundary: {} points after discretization", discretization->points.size());

    double minimumEdgeLength = resolveMinimumEdgeLength(qualitySettings_, sizingField, discretization->points);
    spdlog::info("RCDTMesher::prepareBoundary: minimum edge length = {}", minimumEdgeLength);

    PreparedBoundary boundary{std::move(withoutSlits),
                              &topology,
                              std::move(discretization),
                              minimumEdgeLength,
                              ballBounds,
                              findNarrowSurfaces(*geometry_, topology, minimumSizes.featureWidth),
                              {},
                              reportRemovedSlits(coincident.slits)};

    // From here on only boundary.topology: merging replaces what topology refers to.
    if (qualitySettings_.compositeNarrowSurfaces)
    {
        auto grouping = NarrowSurfaceGrouper::group(*geometry_, *boundary.topology, boundary.narrowSurfaces,
                                                    minimumSizes.featureWidth);
        if (!grouping.automaticCompositeIds.empty())
        {
            boundary.derivedTopology = std::make_unique<Topology3D::Topology3D>(
                Topology3D::CompositeTopologyBuilder::build(*boundary.topology, grouping.composites));
            boundary.topology = boundary.derivedTopology.get();
            boundary.discretization =
                BoundaryDiscretizer3D::discretize(*geometry_, *boundary.topology, discretizationSettings_,
                                                  buildSizingField(*geometry_, *boundary.topology, sizingFieldSettings_));
            spdlog::info("RCDTMesher::prepareBoundary: {} points after discretizing with {} automatic composites",
                         boundary.discretization->points.size(), grouping.automaticCompositeIds.size());
            boundary.narrowSurfaces = std::move(grouping.unmergedNarrowSurfaces);
            boundary.automaticComposites = reportAutomaticComposites(grouping);
        }
    }

    warnNarrowSurfaces(boundary.narrowSurfaces, minimumSizes.featureWidth);
    return boundary;
}

namespace
{

CoincidentSurfaces findCoincidentSurfaces(const Geometry3D::GeometryCollection3D& geometry,
                                          const Topology3D::Topology3D& topology)
{
    auto start = std::chrono::steady_clock::now();
    auto coincident = CoincidentSurfaceFinder::find(geometry, topology);
    auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    spdlog::info("RCDTMesher: {} slits and {} other pairs of coincident surfaces, found in {:.3f} s",
                 coincident.slits.size(), coincident.otherPairs.size(), elapsed);
    return coincident;
}

// The topology without the slits; null when there is none.
std::unique_ptr<Topology3D::Topology3D> closeSlits(const Topology3D::Topology3D& topology,
                                                   const std::vector<Topology3D::Slit>& slits)
{
    if (slits.empty()) return nullptr;
    return std::make_unique<Topology3D::Topology3D>(Topology3D::SlitTopologyBuilder::build(topology, slits));
}

// Logs each removed slit and lists it for the report.
std::vector<RemovedSlit3D> reportRemovedSlits(const std::vector<Topology3D::Slit>& slits)
{
    std::vector<RemovedSlit3D> report;
    for (auto& slit : slits)
    {
        spdlog::info("RCDTMesher: removed the slit between surfaces {} and {}", slit.surfaceIds[0], slit.surfaceIds[1]);
        report.push_back({slit.surfaceIds});
    }
    return report;
}

// The size floor: WeightedDualRestriction scales its tessellation cells from it.
double resolveMinimumEdgeLength(const SurfaceMesh3DQualitySettings& qualitySettings,
                                const std::optional<SizingField3D>& sizingField,
                                const std::vector<Point3D>& points)
{
    if (qualitySettings.minimumEdgeLength) return *qualitySettings.minimumEdgeLength;
    auto derived = sizingField ? MinimumEdgeLengthEstimator::fromSizingField(*sizingField)
                               : MinimumEdgeLengthEstimator::fromPointSpacing(points);
    // The boundary points do not know the element size: without this the
    // tessellation could be coarser than the facets it classifies.
    if (qualitySettings.maximumElementSize)
        derived = std::min(derived, MinimumEdgeLengthEstimator::fromMaximumElementSize(*qualitySettings.maximumElementSize));
    return derived;
}

// No protecting ball is smaller than the floor, and two balls shrink to their
// distance / DISTANCE_DIVISOR, so a feature narrower than DISTANCE_DIVISOR
// floors cannot be resolved. Without a feature width, the width is derived
// from the default floor rather than the floor from a width.
MinimumSizes resolveMinimumSizes(const SurfaceMesh3DQualitySettings& qualitySettings,
                                 const Eigen::AlignedBox3d& boundingBox)
{
    if (qualitySettings.minimumFeatureWidth)
    {
        auto width = *qualitySettings.minimumFeatureWidth;
        return {width, width / ProtectingBallPlacer::DISTANCE_DIVISOR};
    }
    auto minimumBallSize = ProtectingBallPlacer::defaultMinimumSize(boundingBox);
    return {ProtectingBallPlacer::DISTANCE_DIVISOR * minimumBallSize, minimumBallSize};
}

// Neighbouring balls overlap, so balls of half the element size keep the curve
// segments within it. A chord tolerance of 0 turns the check off, which the
// placer spells as infinity.
ProtectingBallBounds resolveBallBounds(const SurfaceMesh3DQualitySettings& qualitySettings, double minimumBallSize)
{
    ProtectingBallBounds bounds{minimumBallSize};
    if (qualitySettings.chordDeviationTolerance > 0.0)
        bounds.chordDeviationTolerance = qualitySettings.chordDeviationTolerance;
    if (!qualitySettings.maximumElementSize) return bounds;

    auto maximumElementSize = *qualitySettings.maximumElementSize;
    bounds.maximumRadius = maximumElementSize / 2.0;
    if (bounds.maximumRadius < minimumBallSize)
    {
        OPENLOOM_THROW_MESH(INVALID_OPERATION,
                            "RCDTMesher: maximumElementSize " + std::to_string(maximumElementSize) +
                                " is less than twice the smallest protecting ball radius, " + std::to_string(minimumBallSize) +
                                "; raise it, or lower minimumFeatureWidth");
    }
    return bounds;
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
    return narrowSurfaces;
}

void warnNarrowSurfaces(const std::vector<NarrowSurface3D>& narrowSurfaces, double minimumFeatureWidth)
{
    for (auto& narrowSurface : narrowSurfaces)
    {
        auto& points = narrowSurface.points;
        spdlog::warn("RCDTMesher: surface {} is {} wide, between ({}, {}, {}) and ({}, {}, {}): narrower than the "
                     "minimum feature width {}, the mesh may not resolve it",
                     narrowSurface.surfaceId, narrowSurface.width, points[0].x(), points[0].y(), points[0].z(),
                     points[1].x(), points[1].y(), points[1].z(), minimumFeatureWidth);
    }
}

// Logs each automatic composite and copies it for the report.
std::vector<AutomaticComposite3D> reportAutomaticComposites(const NarrowSurfaceGrouping& grouping)
{
    std::vector<AutomaticComposite3D> report;
    for (auto& compositeId : grouping.automaticCompositeIds)
    {
        auto& composite = *std::ranges::find(grouping.composites, compositeId, &Topology3D::CompositeSurface::id);
        spdlog::info("RCDTMesher: narrow surfaces merged as composite {}: {}", composite.id,
                     fmt::join(composite.surfaceIds, ", "));
        report.push_back({composite.id, composite.surfaceIds});
    }
    return report;
}

std::optional<SizingField3D> buildSizingField(const Geometry3D::GeometryCollection3D& geometry,
                                              const Topology3D::Topology3D& topology,
                                              const std::optional<SizingFieldSettings3D>& sizingFieldSettings)
{
    if (!sizingFieldSettings) return std::nullopt;
    return SizingFieldBuilder3D::build(geometry, topology, *sizingFieldSettings);
}

void requirePositiveIfSet(const std::optional<double>& value, const std::string& name)
{
    if (!value || (*value > 0.0 && std::isfinite(*value))) return;
    OPENLOOM_THROW_MESH(INVALID_OPERATION, "RCDTMesher: " + name +
                                               " must be finite and strictly positive when set; "
                                               "leave it unset to derive it from the geometry");
}

void requireValidChordTolerance(double tolerance)
{
    if (tolerance >= 0.0 && std::isfinite(tolerance)) return;
    OPENLOOM_THROW_MESH(INVALID_OPERATION, "RCDTMesher: chordDeviationTolerance must be finite and not negative; "
                                           "0 turns the chord check off");
}

// Reaching the insertion cap only costs quality, and refinement has warned of
// it, unless it leaves elements larger than the caller asked for.
void requireSizeReached(bool tooLargeElementLeft, const SurfaceMesh3DQualitySettings& qualitySettings)
{
    if (!tooLargeElementLeft) return;
    OPENLOOM_THROW_MESH(GENERATION_FAILED,
                        "RCDTMesher: refinement stopped at maxRefinementIterations (" +
                            std::to_string(qualitySettings.maxRefinementIterations) +
                            ") with elements still larger than maximumElementSize " +
                            std::to_string(*qualitySettings.maximumElementSize) + "; raise either");
}

// Boissonnat-Oudot protecting balls: corner and curve points enter the initial
// triangulation as weighted points, so every crease appears as an edge chain.
// Returns the nodes of the balls the surface cap floored, for the defect report.
std::unordered_set<NodeId> buildInitialTriangulation(MeshingContext3D& context,
                                                     DiscretizationResult3D& discretization,
                                                     const Geometry3D::GeometryCollection3D& geometry,
                                                     const Topology3D::Topology3D& topology,
                                                     const ProtectingBallBounds& ballBounds)
{
    // Meshing step 2: place the protecting balls
    auto balls = ProtectingBallPlacer::place(discretization, topology, geometry, ballBounds);

    // Meshing step 3: build the weighted Delaunay tetrahedralization, then record the curve segments
    auto& meshData = context.getMeshData();
    auto delaunayResult = Delaunay3D::triangulate(context.getOperations(),
                                                  discretization.points,
                                                  discretization.geometryIds,
                                                  balls.weights);

    spdlog::info("RCDTMesher::buildInitialTriangulation: Delaunay3D produced {} nodes, {} elements",
                 meshData.getNodeCount(), meshData.getElementCount());

    context.getMutator().setCurveSegmentManager(
        CurveSegmentBuilder::build(topology, geometry, discretization, delaunayResult.pointIndexToNodeIdMap));

    spdlog::info("RCDTMesher::buildInitialTriangulation: {} curve segments added",
                 meshData.getCurveSegmentManager().size());

    return toNodeIds(balls.flooredBySurfaceCap, delaunayResult.pointIndexToNodeIdMap);
}

std::unordered_set<NodeId> toNodeIds(const std::unordered_set<std::size_t>& pointIndices,
                                     const std::map<size_t, NodeId>& pointIndexToNodeIdMap)
{
    std::unordered_set<NodeId> nodeIds;
    for (auto index : pointIndices)
        nodeIds.insert(pointIndexToNodeIdMap.at(index));
    return nodeIds;
}

// Smoothing and sliver perturbation only move the SurfaceMesh3D copy, but
// extractVolumeMesh() reads the live MeshData3D, so the positions are synced back.
void synchronizeNodePositions(MeshingContext3D& context, const SurfaceMesh3D& surfaceMesh)
{
    auto& mutator = context.getMutator();
    for (size_t nodeIndex = 0; nodeIndex < surfaceMesh.nodes.size(); ++nodeIndex)
    {
        NodeId nodeId{nodeIndex};
        if (context.getMeshData().getNode(nodeId)) mutator.moveNode(nodeId, surfaceMesh.nodes[nodeIndex]);
    }
}

void improveNodePositions(MeshingContext3D& context,
                          const Geometry3D::GeometryCollection3D& geometry,
                          const Topology3D::CompositeSurfaceCollection& composites,
                          SurfaceMesh3D& surfaceMesh,
                          const SurfaceMesh3DQualitySettings& qualitySettings,
                          bool meshingVolume)
{
    // In volume mode neither step may turn the solid's tetrahedra inside out.
    std::vector<std::array<NodeId, 4>> tetrahedra;
    if (meshingVolume) tetrahedra = RCDTMeshExtractor::extractTetrahedra(context.getMeshData());
    if (qualitySettings.smoothingIterations > 0)
    {
        spdlog::info("RCDTMesher: smoothing surface mesh ({} iterations)", qualitySettings.smoothingIterations);
        SurfaceMeshSmoother::smooth(geometry, composites, surfaceMesh, qualitySettings.smoothingIterations, tetrahedra,
                                    qualitySettings.sliverDihedralAngleDegrees);
    }
    if (meshingVolume) SliverPerturber::perturb(geometry, composites, surfaceMesh, tetrahedra, qualitySettings);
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
    requireSizeReached(refiner.hasReachedInsertionCap() && refiner.hasTooLargeFacet(), qualitySettings);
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
    requireSizeReached(refiner.hasReachedInsertionCap() && refiner.hasTooLargeElement(), qualitySettings);
    auto restrictedFaces = refiner.getRestrictedFaces();
    SliverExuder(context, refiner.getRestriction(), restrictedFaces, qualitySettings.sliverDihedralAngleDegrees).exude();
    return restrictedFaces;
}

// The defects the audit found, completed with the findings about whole
// surfaces, logged.
std::unique_ptr<BoundaryDefectReport3D> completeAndLogReport(BoundaryDefectReport3D report,
                                                             std::vector<std::string> unmeshedSurfaceIds,
                                                             std::vector<NarrowSurface3D> narrowSurfaces,
                                                             std::vector<AutomaticComposite3D> automaticComposites,
                                                             std::vector<RemovedSlit3D> removedSlits)
{
    report.unmeshedSurfaceIds = std::move(unmeshedSurfaceIds);
    report.narrowSurfaces = std::move(narrowSurfaces);
    report.automaticComposites = std::move(automaticComposites);
    report.removedSlits = std::move(removedSlits);
    BoundaryDefectReporter::logSummary(report);
    return std::make_unique<BoundaryDefectReport3D>(std::move(report));
}

/// The edges bounding exactly one face, in sorted order, as if the faces of
/// ignoredCompositeIds were not there. A seam or an edge inside a face lists
/// that face once per side, so it is not open; a degenerate edge has no length
/// and so leaves no opening.
std::vector<std::string> findOpenEdges(const Geometry3D::GeometryCollection3D& geometry,
                                       const Topology3D::Topology3D& topology,
                                       const std::unordered_set<std::string>& ignoredCompositeIds)
{
    auto& composites = topology.getCompositeSurfaceCollection();
    auto& seams = topology.getSeamCollection();
    std::vector<std::string> openEdgeIds;
    for (auto& edgeId : topology.getAllEdgeIds())
    {
        // A twin repeats its original and has no geometry of its own
        if (seams.isSeamTwin(edgeId)) continue;

        auto sides = std::ranges::count_if(topology.getEdge(edgeId).getAdjacentSurfaceIds(),
                                           [&](const std::string& surfaceId)
                                           { return !ignoredCompositeIds.contains(composites.getCompositeId(surfaceId)); });
        if (sides == 1 && !geometry.getEdge(edgeId)->isDegenerate())
            openEdgeIds.push_back(edgeId);
    }
    std::ranges::sort(openEdgeIds);
    return openEdgeIds;
}

/// A face with an open edge separates nothing, so such faces are set aside
/// until none is left. What remains is closed: a solid survives a loose face
/// beside it, while an open shell disappears. A composite goes as one face,
/// since the edges joining its members are not in the topology.
bool hasClosedShell(const Geometry3D::GeometryCollection3D& geometry, const Topology3D::Topology3D& topology)
{
    auto& composites = topology.getCompositeSurfaceCollection();
    std::unordered_set<std::string> ignoredCompositeIds;
    for (auto openEdgeIds = findOpenEdges(geometry, topology, ignoredCompositeIds); !openEdgeIds.empty();
         openEdgeIds = findOpenEdges(geometry, topology, ignoredCompositeIds))
    {
        for (auto& edgeId : openEdgeIds)
        {
            for (auto& surfaceId : topology.getEdge(edgeId).getAdjacentSurfaceIds())
                ignoredCompositeIds.insert(composites.getCompositeId(surfaceId));
        }
    }
    return std::ranges::any_of(topology.getAllSurfaceIds(),
                               [&](const std::string& surfaceId)
                               { return !ignoredCompositeIds.contains(composites.getCompositeId(surfaceId)); });
}

/// The pairs as `a and b, c and d`.
std::string formatPairs(const std::vector<std::array<std::string, 2>>& surfaceIdPairs)
{
    std::vector<std::string> names;
    for (auto& [surfaceId0, surfaceId1] : surfaceIdPairs)
        names.push_back(surfaceId0 + " and " + surfaceId1);
    return fmt::format("{}", fmt::join(names, ", "));
}

std::string formatSlits(const std::vector<Topology3D::Slit>& slits)
{
    std::vector<std::array<std::string, 2>> pairs;
    for (auto& slit : slits)
        pairs.push_back(slit.surfaceIds);
    return formatPairs(pairs);
}

// No facet where two surfaces lie on each other can be told to be on one of
// them, so refinement would run to the insertion cap. Slits can be removed from
// the topology, unless removeSlits is off; any other pair is refused.
void requireOnlyRemovableSlits(const CoincidentSurfaces& coincident, bool removeSlits)
{
    std::string refusals;
    if (!coincident.otherPairs.empty())
        refusals = "; coincident surfaces: " + formatPairs(coincident.otherPairs);
    if (!removeSlits && !coincident.slits.empty())
        refusals += "; slits, which would be removed if removeSlits were on: " + formatSlits(coincident.slits);
    if (refusals.empty()) return;

    OPENLOOM_THROW_MESH(INVALID_OPERATION,
                        "RCDTMesher: the CAD model has surfaces that lie on each other, which cannot be meshed" +
                            refusals);
}

// A sheet modelled as two identical surfaces that share all their edges is a
// slit and nothing else. Each surface is in one slit at most.
void requireNotOnlySlits(const Topology3D::Topology3D& topology, const std::vector<Topology3D::Slit>& slits)
{
    if (slits.empty() || 2 * slits.size() < topology.getAllSurfaceIds().size()) return;
    OPENLOOM_THROW_MESH(INVALID_OPERATION,
                        "RCDTMesher: the CAD model has no surfaces but slits, pairs of surfaces that lie on each "
                        "other; removing them would leave nothing to mesh: " +
                            formatSlits(slits));
}

void requireClosedCadShell(const Geometry3D::GeometryCollection3D& geometry, const Topology3D::Topology3D& topology)
{
    if (hasClosedShell(geometry, topology)) return;

    auto openEdgeIds = findOpenEdges(geometry, topology, {});
    OPENLOOM_THROW_MESH(INVALID_TOPOLOGY,
                        "RCDTMesher::meshVolume: the CAD model has no closed shell, so it encloses no volume; " +
                            std::to_string(openEdgeIds.size()) +
                            " edges bound only one face: " +
                            fmt::format("{}", fmt::join(openEdgeIds, ", ")));
}

// Losing every surface leaves no edge to be defective, so the checks below
// would let an empty mesh through.
void requireNonEmptyBoundary(const RestrictedFaceMap& restrictedFaces)
{
    if (!restrictedFaces.empty()) return;

    OPENLOOM_THROW_MESH(GENERATION_FAILED,
                        "RCDTMesher: no surface received any triangles, so the mesh would be empty; a smaller "
                        "minimumFeatureWidth may help; see getBoundaryDefects()");
}

// Only a hole is refused: it lets AmbientTetrahedronRemover's flood fill walk
// into the solid and delete its tetrahedra (OPE-185). An excess,
// surface-mismatched or folded face still separates inside from outside, so
// those are reported to the caller but do not stop the volume mesh.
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
                            " surface mismatch, " +
                            std::to_string(BoundaryDefectReporter::count(report, BoundaryDefectKind3D::FoldedFaces)) +
                            " folded), so the solid's interior cannot be separated "
                            "from the ambient tetrahedra; see getBoundaryDefects()");
}

// Of the defects only a fold is refused: two triangles lying on top of each
// other are no surface at all, while the others are reported to the caller
// (OPE-215). An edge carrying many triangles is not a fold -- several
// surfaces may meet there.
void requireNoFoldedFaces(const BoundaryDefectReport3D& report)
{
    auto foldedEdges = BoundaryDefectReporter::count(report, BoundaryDefectKind3D::FoldedFaces);
    if (foldedEdges == 0) return;

    OPENLOOM_THROW_MESH(GENERATION_FAILED,
                        "RCDTMesher::meshSurface: " + std::to_string(foldedEdges) +
                            " edges carry two triangles folded onto each other; see getBoundaryDefects()");
}

// A loose face beside a solid that lost all its surfaces passes the boundary
// checks: it has triangles and no hole, but encloses nothing.
void requireEnclosedTetrahedra(const MeshData3D& meshData)
{
    if (!RCDTMeshExtractor::extractTetrahedra(meshData).empty()) return;

    OPENLOOM_THROW_MESH(GENERATION_FAILED,
                        "RCDTMesher::meshVolume: the meshed surfaces enclose no tetrahedra, so the volume mesh would be "
                        "empty; a smaller minimumFeatureWidth may help; see getBoundaryDefects()");
}

} // namespace

} // namespace Meshing
