#include "Meshing/Core/3D/RCDT/SliverExuder.h"

#include "Meshing/Connectivity/FaceKey.h"
#include "Meshing/Core/3D/General/ElementGeometry3D.h"
#include "Meshing/Core/3D/General/MeshOperations3D.h"
#include "Meshing/Core/3D/General/MeshingContext3D.h"
#include "Meshing/Core/3D/General/RobustPredicates3D.h"
#include "Meshing/Core/3D/General/WeightIncreaseRegion.h"
#include "Meshing/Core/3D/RCDT/AmbientTetrahedronClassifier.h"
#include "Meshing/Core/3D/RCDT/WeightedDualRestriction.h"
#include "Meshing/Data/3D/MeshData3D.h"
#include "Meshing/Data/3D/MeshMutator3D.h"
#include "Meshing/Data/3D/TetrahedronElement.h"
#include "Meshing/Data/Base/MeshConnectivity.h"
#include "spdlog/spdlog.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace Meshing
{

namespace
{

// CGAL Slivers_exuder's sq_delta: a pumped weight stays below this fraction of
// the squared distance to the vertex's nearest neighbour.
constexpr double SQUARED_DELTA = 0.15;

// Weights tried per vertex, evenly spaced up to that limit.
constexpr int WEIGHT_STEPS = 16;

// Passes over the slivers; each starts from a fresh inside/outside labelling.
constexpr int MAXIMUM_PASSES = 10;

std::array<Point3D, 4> pointsOf(const std::array<NodeId, 4>& nodeIds, const MeshData3D& meshData);
std::array<NodeId, 4> nodeIdsOf(ElementId elementId, const MeshData3D& meshData);
bool isBoundingNode(NodeId nodeId, const MeshData3D& meshData);
double worstAngleOf(const std::vector<ElementId>& elements, const MeshData3D& meshData);
std::optional<double> worstAngleAfter(NodeId nodeId,
                                      const std::vector<ElementId>& cavity,
                                      const MeshData3D& meshData,
                                      const MeshQueries3D& queries);
bool destroysRestrictedFace(NodeId nodeId,
                            const std::vector<ElementId>& cavity,
                            const MeshData3D& meshData,
                            const RestrictedFaceMap& restrictedFaces);
std::optional<double> improvedWorstAngle(NodeId nodeId,
                                         const std::vector<ElementId>& cavity,
                                         const MeshData3D& meshData,
                                         const MeshQueries3D& queries,
                                         const RestrictedFaceMap& restrictedFaces);
std::unordered_set<FaceKey, FaceKeyHash> facesOf(const std::vector<ElementId>& elements, const MeshData3D& meshData);
std::unordered_set<NodeId> weightedNodesOf(const MeshData3D& meshData);

} // namespace

SliverExuder::SliverExuder(MeshingContext3D& context,
                           const WeightedDualRestriction& restriction,
                           const RestrictedFaceMap& restrictedFaces,
                           double sliverAngleDegrees) :
    context_(&context),
    restriction_(&restriction),
    restrictedFaces_(&restrictedFaces),
    sliverAngleDegrees_(sliverAngleDegrees),
    protectingBallNodes_(weightedNodesOf(context.getMeshData()))
{
}

void SliverExuder::exude()
{
    if (!(sliverAngleDegrees_ > 0.0)) return;

    auto initial = findSlivers();
    std::size_t pumped = 0;
    for (int pass = 0; pass < MAXIMUM_PASSES; ++pass)
    {
        bool changed = false;
        for (auto [angle, elementId] : findSlivers())
        {
            if (!context_->getMeshData().getElement(elementId)) continue;
            for (auto nodeId : nodeIdsOf(elementId, context_->getMeshData()))
            {
                if (!pumpVertex(nodeId)) continue;
                ++pumped;
                changed = true;
                break;
            }
        }
        if (!changed) break;
    }

    auto remaining = findSlivers();
    spdlog::info("SliverExuder: {} vertices pumped; slivers below {} degrees {} -> {}, worst {:.3f} -> {:.3f} degrees",
                 pumped, sliverAngleDegrees_, initial.size(), remaining.size(),
                 initial.empty() ? sliverAngleDegrees_ : initial.front().first,
                 remaining.empty() ? sliverAngleDegrees_ : remaining.front().first);
}

/// The slivers inside the domain, worst first.
std::vector<std::pair<double, ElementId>> SliverExuder::findSlivers() const
{
    auto& meshData = context_->getMeshData();
    auto ambient = AmbientTetrahedronClassifier::classify(meshData, context_->getConnectivity(), *restrictedFaces_);
    std::vector<std::pair<double, ElementId>> slivers;
    for (auto& [elementId, element] : meshData.getElements())
    {
        if (!dynamic_cast<const TetrahedronElement*>(element.get()) || ambient.contains(elementId)) continue;
        auto angle = ElementGeometry3D::computeMinimumDihedralAngle(pointsOf(nodeIdsOf(elementId, meshData), meshData));
        if (angle < sliverAngleDegrees_) slivers.emplace_back(angle, elementId);
    }
    std::sort(slivers.begin(), slivers.end());
    return slivers;
}

/// Raises nodeId's weight to the candidate that leaves the best worst angle
/// around it and keeps every restriction. False if no candidate does.
bool SliverExuder::pumpVertex(NodeId nodeId)
{
    auto& meshData = context_->getMeshData();
    if (isBoundingNode(nodeId, meshData) || protectingBallNodes_.contains(nodeId)) return false;
    if (wouldFailAgain(nodeId)) return false;

    WeightIncreaseRegion region(nodeId, meshData, context_->getConnectivity());
    auto candidates = findCandidates(nodeId, region);
    if (candidates.empty())
    {
        rememberFailure(nodeId, region);
        return false;
    }
    std::sort(candidates.begin(), candidates.end(),
              [](const Candidate& left, const Candidate& right)
              { return left.worstAngle > right.worstAngle; });
    for (auto& candidate : candidates)
        if (apply(nodeId, candidate)) return true;
    return false;
}

/// Whether the last attempt to pump nodeId found no candidate and everything it
/// looked at is still there, so that repeating it would find none either.
///
/// This is exact. An attempt reads only the remembered tetrahedra, the positions
/// and weights of their nodes, and the restricted faces, which are constant.
/// Positions never move, a weight changes only together with the removal of the
/// vertex's whole star, and element ids are never reused.
bool SliverExuder::wouldFailAgain(NodeId nodeId)
{
    auto entry = failedAttempts_.find(nodeId);
    if (entry == failedAttempts_.end()) return false;
    auto& meshData = context_->getMeshData();
    auto unchanged = std::ranges::all_of(entry->second, [&meshData](ElementId elementId)
                                         { return meshData.getElement(elementId) != nullptr; });
    if (unchanged) return true;
    failedAttempts_.erase(entry);
    return false;
}

/// Only for attempts without a candidate. One whose candidates were all undone
/// has to be repeated: undoing gives the restored tetrahedra new ids, and ids
/// decide the order of slivers with equal angles.
void SliverExuder::rememberFailure(NodeId nodeId, const WeightIncreaseRegion& region)
{
    auto lookedAt = region.getElements();
    auto& rejected = region.getRejectedNeighbours();
    lookedAt.insert(lookedAt.end(), rejected.begin(), rejected.end());
    failedAttempts_.insert_or_assign(nodeId, std::move(lookedAt));
}

/// Every tried weight, between the vertex's current weight and the limit,
/// whose retriangulation is valid and improves the worst angle among the
/// tetrahedra it replaces. Weights that replace the same tetrahedra are listed
/// one by one, with equal angles. Grows region, nodeId's, to the highest weight.
std::vector<SliverExuder::Candidate> SliverExuder::findCandidates(NodeId nodeId, WeightIncreaseRegion& region) const
{
    auto& meshData = context_->getMeshData();
    auto& connectivity = context_->getConnectivity();
    auto& point = meshData.getNode(nodeId)->getCoordinates();

    double nearestSquared = std::numeric_limits<double>::max();
    for (auto elementId : connectivity.getNodeElements(nodeId))
        for (auto otherId : nodeIdsOf(elementId, meshData))
            if (otherId != nodeId)
                nearestSquared = std::min(nearestSquared, (meshData.getNode(otherId)->getCoordinates() - point).squaredNorm());
    auto maximumWeight = SQUARED_DELTA * nearestSquared;
    auto currentWeight = meshData.getNode(nodeId)->getWeight();

    std::vector<Candidate> candidates;
    if (maximumWeight <= currentWeight) return candidates;
    std::optional<double> improvedAngle;
    for (int step = 1; step <= WEIGHT_STEPS; ++step)
    {
        auto weight = currentWeight + (maximumWeight - currentWeight) * step / WEIGHT_STEPS;
        auto grew = region.grow(weight);
        // The first weight replaces at least the vertex's star, grown or not.
        if (grew || step == 1)
        {
            improvedAngle = improvedWorstAngle(nodeId, region.getElements(), meshData,
                                               context_->getOperations().getQueries(), *restrictedFaces_);
        }
        if (improvedAngle) candidates.push_back({weight, *improvedAngle});
    }
    return candidates;
}

/// Applies candidate, then undoes it unless the restriction is unchanged. The
/// cavity is found afresh: undoing an earlier candidate renumbers the
/// tetrahedra it restores.
bool SliverExuder::apply(NodeId nodeId, const Candidate& candidate)
{
    auto& meshData = context_->getMeshData();
    auto oldWeight = meshData.getNode(nodeId)->getWeight();
    WeightIncreaseRegion region(nodeId, meshData, context_->getConnectivity());
    region.grow(candidate.weight);
    auto& cavity = region.getElements();
    auto oldFaces = facesOf(cavity, meshData);
    auto removed = context_->getOperations().raiseVertexWeight(nodeId, candidate.weight, cavity);
    if (keepsRestriction(nodeId, oldFaces)) return true;
    restore(nodeId, oldWeight, removed);
    return false;
}

/// Whether the weight change kept the restriction: no restricted face of the
/// replaced tetrahedra (oldFaces) is gone, and every face of the tetrahedra
/// around nodeId -- all the faces the change created or gave a new
/// neighbour -- is restricted exactly as before, to the same surface.
bool SliverExuder::keepsRestriction(NodeId nodeId, const std::unordered_set<FaceKey, FaceKeyHash>& oldFaces) const
{
    auto& meshData = context_->getMeshData();
    auto& connectivity = context_->getConnectivity();
    auto faces = facesOf(connectivity.getNodeElements(nodeId), meshData);
    for (auto& face : oldFaces)
        if (restrictedFaces_->contains(face) && !faces.contains(face)) return false;

    for (auto& face : faces)
    {
        auto restricted = restriction_->restrict(face, meshData, connectivity);
        auto before = restrictedFaces_->find(face);
        if (restricted.has_value() != (before != restrictedFaces_->end())) return false;
        if (restricted && restricted->surfaceId != before->second) return false;
    }
    return true;
}

void SliverExuder::restore(NodeId nodeId, double weight, const std::vector<std::array<NodeId, 4>>& removed)
{
    auto& mutator = context_->getMutator();
    auto star = context_->getConnectivity().getNodeElements(nodeId);
    for (auto elementId : star)
        mutator.removeElement(elementId);
    mutator.setNodeWeight(nodeId, weight);
    for (auto& nodeIds : removed)
        mutator.addElement(std::make_unique<TetrahedronElement>(nodeIds));
}

namespace
{

std::array<Point3D, 4> pointsOf(const std::array<NodeId, 4>& nodeIds, const MeshData3D& meshData)
{
    return {meshData.getNode(nodeIds[0])->getCoordinates(), meshData.getNode(nodeIds[1])->getCoordinates(),
            meshData.getNode(nodeIds[2])->getCoordinates(), meshData.getNode(nodeIds[3])->getCoordinates()};
}

std::array<NodeId, 4> nodeIdsOf(ElementId elementId, const MeshData3D& meshData)
{
    auto& nodeIds = dynamic_cast<const TetrahedronElement*>(meshData.getElement(elementId))->getNodeIds();
    return {nodeIds[0], nodeIds[1], nodeIds[2], nodeIds[3]};
}

bool isBoundingNode(NodeId nodeId, const MeshData3D& meshData)
{
    auto& bounding = meshData.getBoundingNodeIds();
    return bounding && std::find(bounding->begin(), bounding->end(), nodeId) != bounding->end();
}

double worstAngleOf(const std::vector<ElementId>& elements, const MeshData3D& meshData)
{
    double worst = 180.0;
    for (auto elementId : elements)
        worst = std::min(worst, ElementGeometry3D::computeMinimumDihedralAngle(pointsOf(nodeIdsOf(elementId, meshData), meshData)));
    return worst;
}

/// The worst angle of the tetrahedra nodeId would be fanned into over the
/// cavity's boundary. nullopt when the fan is not a valid retriangulation: a
/// cavity vertex missing from the boundary (raising the weight hides it), or
/// a boundary face flat with, or containing, nodeId.
std::optional<double> worstAngleAfter(NodeId nodeId,
                                      const std::vector<ElementId>& cavity,
                                      const MeshData3D& meshData,
                                      const MeshQueries3D& queries)
{
    auto boundary = queries.findCavityBoundary(cavity);
    std::unordered_set<NodeId> boundaryNodes;
    for (auto& face : boundary)
        boundaryNodes.insert(face.begin(), face.end());
    if (boundaryNodes.contains(nodeId)) return std::nullopt;
    for (auto elementId : cavity)
        for (auto otherId : nodeIdsOf(elementId, meshData))
            if (otherId != nodeId && !boundaryNodes.contains(otherId)) return std::nullopt;

    auto& apex = meshData.getNode(nodeId)->getCoordinates();
    double worst = 180.0;
    for (auto& face : boundary)
    {
        auto points = pointsOf({face[0], face[1], face[2], nodeId}, meshData);
        if (RobustPredicates3D::orientationSign(points[0], points[1], points[2], apex) == 0) return std::nullopt;
        worst = std::min(worst, ElementGeometry3D::computeMinimumDihedralAngle(points));
    }
    return worst;
}

/// Whether a restricted face lies inside the cavity where the weight change
/// is sure to destroy it. A face through nodeId may come back in the fan, so
/// SliverExuder::keepsRestriction() decides those.
bool destroysRestrictedFace(NodeId nodeId,
                            const std::vector<ElementId>& cavity,
                            const MeshData3D& meshData,
                            const RestrictedFaceMap& restrictedFaces)
{
    std::unordered_map<FaceKey, int, FaceKeyHash> count;
    for (auto elementId : cavity)
        for (auto& faceNodes : dynamic_cast<const TetrahedronElement*>(meshData.getElement(elementId))->getFaces())
            ++count[FaceKey(faceNodes)];
    for (auto& [face, occurrences] : count)
        if (occurrences == 2 && std::find(face.nodeIds.begin(), face.nodeIds.end(), nodeId) == face.nodeIds.end() &&
            restrictedFaces.contains(face)) return true;
    return false;
}

/// The worst angle after retriangulating cavity from nodeId, if that is valid,
/// destroys no restricted face and beats the worst angle in the cavity now.
std::optional<double> improvedWorstAngle(NodeId nodeId,
                                         const std::vector<ElementId>& cavity,
                                         const MeshData3D& meshData,
                                         const MeshQueries3D& queries,
                                         const RestrictedFaceMap& restrictedFaces)
{
    auto after = worstAngleAfter(nodeId, cavity, meshData, queries);
    if (!after || *after <= worstAngleOf(cavity, meshData)) return std::nullopt;
    if (destroysRestrictedFace(nodeId, cavity, meshData, restrictedFaces)) return std::nullopt;
    return after;
}

std::unordered_set<FaceKey, FaceKeyHash> facesOf(const std::vector<ElementId>& elements, const MeshData3D& meshData)
{
    std::unordered_set<FaceKey, FaceKeyHash> faces;
    for (auto elementId : elements)
        for (auto& faceNodes : dynamic_cast<const TetrahedronElement*>(meshData.getElement(elementId))->getFaces())
            faces.insert(FaceKey(faceNodes));
    return faces;
}

std::unordered_set<NodeId> weightedNodesOf(const MeshData3D& meshData)
{
    std::unordered_set<NodeId> weighted;
    for (auto& [nodeId, node] : meshData.getNodes())
        if (node->getWeight() != 0.0) weighted.insert(nodeId);
    return weighted;
}

} // namespace

} // namespace Meshing
