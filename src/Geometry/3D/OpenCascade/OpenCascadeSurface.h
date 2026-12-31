#pragma once

#include "Common/BoundingBox2D.h"
#include "Geometry/3D/Base/ISurface3D.h"
#include <TopoDS_Face.hxx>
#include <memory>
#include <optional>

// Forward declared to keep OpenCASCADE headers out of translation units that
// only need the ISurface3D interface.
class BRepAdaptor_Surface;
class BRepTopAdaptor_FClass2d;
class ShapeAnalysis_Surface;

namespace Geometry3D
{

/**
 * @brief OpenCASCADE implementation of Surface
 */
class OpenCascadeSurface : public ISurface3D
{
public:
    explicit OpenCascadeSurface(const TopoDS_Face& face);
    // Defined in the .cpp, where the cached OpenCASCADE types are complete.
    ~OpenCascadeSurface() override;

    std::optional<Meshing::Vector3D> getNormal(double u, double v) const override;
    Meshing::Point3D getPoint(double u, double v) const override;
    SurfaceDerivatives getFirstDerivatives(double u, double v) const override;
    Common::BoundingBox2D getParameterBounds() const override;
    std::optional<double> getGap(const Meshing::Point3D& point) const override;
    std::optional<Meshing::Point2D> projectPointToUnderlyingSurface(
        const Meshing::Point3D& point) const override;
    std::optional<Meshing::Point2D> projectPointToUnderlyingSurface(
        const Meshing::Point3D& point,
        const Meshing::Point2D& seedUV) const override;
    std::string getId() const override;
    std::optional<PrincipalCurvatures> getPrincipalCurvatures(double u, double v) const override;
    bool isUVWithinTrimmedBoundary(double u, double v) const override;
    std::optional<std::vector<Common::BoundingBox2D>> getTrimCurveBounds(double maximumUExtent,
                                                                         double maximumVExtent) const override;
    /// Meshes a copy of the face with BRepMesh, so the CAD shape is never
    /// written to; warns and returns nullopt when BRepMesh fails or reports
    /// a partial mesh.
    std::optional<SurfaceTriangulation> triangulateTrimmedPatch(double deflection) const override;

private:
    // The adaptor, analyzer, classifier and parameter bounds are built lazily
    // on first use and reused. Each is expensive to construct and the surface
    // is queried thousands of times during tessellation and classification:
    // ShapeAnalysis_Surface builds an internal extrema grid on first use, and
    // BRepTopAdaptor_FClass2d and the bounds walk every edge and trim curve of
    // the face, so rebuilding any of them per call dominates the runtime.
    TopoDS_Face face_;
    mutable std::unique_ptr<BRepAdaptor_Surface> surfaceAdaptor_;
    mutable std::unique_ptr<ShapeAnalysis_Surface> surfaceAnalyzer_;
    mutable std::unique_ptr<BRepTopAdaptor_FClass2d> uvClassifier_;
    mutable std::optional<Common::BoundingBox2D> parameterBounds_;
};

} // namespace Geometry3D