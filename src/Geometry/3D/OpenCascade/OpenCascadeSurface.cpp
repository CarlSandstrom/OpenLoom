#include "OpenCascadeSurface.h"
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRep_Tool.hxx>
#include <BndLib_Add2dCurve.hxx>
#include <Bnd_Box2d.hxx>
#include <Geom2d_Curve.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <GeomLProp_SLProps.hxx>
#include <IMeshData_Status.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <ShapeAnalysis_Surface.hxx>
#include <TopAbs_State.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Shape.hxx>
#include <algorithm>
#include <cmath>
#include <functional>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Vec.hxx>
#include <spdlog/spdlog.h>
#include <sstream>
#include <utility>

namespace
{
// The part of a curve in a face's parameter plane that one edge of the face follows.
struct TrimCurve
{
    Handle(Geom2d_Curve) curve;
    double first = 0.0;
    double last = 0.0;
};

template <typename T, typename... Arguments>
T& getOrCreate(std::unique_ptr<T>& cache, Arguments&&... arguments);
std::optional<std::vector<TrimCurve>> collectTrimCurves(const TopoDS_Face& face);
bool leavesOpening(const std::vector<TrimCurve>& trimCurves, double maximumUExtent, double maximumVExtent);
void appendBounds(const TrimCurve& trimCurve, double maximumUExtent, double maximumVExtent, int remainingHalvings,
                  std::vector<Common::BoundingBox2D>& bounds);
gp_Pnt toOpenCascadePoint(const Meshing::Point3D& point);
Geometry3D::SurfaceTriangulation toSurfaceTriangulation(const Poly_Triangulation& triangulation,
                                                        const TopLoc_Location& location);
} // namespace

namespace Geometry3D
{

OpenCascadeSurface::OpenCascadeSurface(const TopoDS_Face& face) :
    face_(face)
{
}

// Defined here, where the cached OpenCASCADE types are complete, as
// std::unique_ptr's destructor requires.
OpenCascadeSurface::~OpenCascadeSurface() = default;

std::optional<Meshing::Vector3D> OpenCascadeSurface::getNormal(double u, double v) const
{
    GeomLProp_SLProps properties(BRep_Tool::Surface(face_), u, v, 1, Precision::Confusion());
    if (!properties.IsNormalDefined()) return std::nullopt;

    gp_Vec normal = properties.Normal();
    if (face_.Orientation() == TopAbs_REVERSED) normal.Reverse();
    return Meshing::Vector3D(normal.X(), normal.Y(), normal.Z());
}

std::optional<PrincipalCurvatures> OpenCascadeSurface::getPrincipalCurvatures(double u,
                                                                              double v) const
{
    GeomLProp_SLProps properties(BRep_Tool::Surface(face_), u, v, 2, Precision::Confusion());

    if (!properties.IsCurvatureDefined()) return std::nullopt;

    double minimum = properties.MinCurvature();
    double maximum = properties.MaxCurvature();

    // OCC signs both curvatures against the underlying geometric surface's
    // own normal. getNormal() reverses that normal for a REVERSED face, so
    // the signs must be reversed here too or the two would disagree about
    // which way the surface bends. Negating swaps the ordering as well,
    // since -maximum <= -minimum.
    if (face_.Orientation() == TopAbs_REVERSED)
    {
        return PrincipalCurvatures{-maximum, -minimum};
    }

    return PrincipalCurvatures{minimum, maximum};
}

Meshing::Point3D OpenCascadeSurface::getPoint(double u, double v) const
{
    gp_Pnt point = getOrCreate(surfaceAdaptor_, face_).Value(u, v);
    return Meshing::Point3D(point.X(), point.Y(), point.Z());
}

SurfaceDerivatives OpenCascadeSurface::getFirstDerivatives(double u, double v) const
{
    gp_Pnt point;
    gp_Vec derivativeU;
    gp_Vec derivativeV;
    getOrCreate(surfaceAdaptor_, face_).D1(u, v, point, derivativeU, derivativeV);
    return {{point.X(), point.Y(), point.Z()},
            {derivativeU.X(), derivativeU.Y(), derivativeU.Z()},
            {derivativeV.X(), derivativeV.Y(), derivativeV.Z()}};
}

Common::BoundingBox2D OpenCascadeSurface::getParameterBounds() const
{
    auto& adaptor = getOrCreate(surfaceAdaptor_, face_);
    return Common::BoundingBox2D(adaptor.FirstUParameter(), adaptor.LastUParameter(),
                                 adaptor.FirstVParameter(), adaptor.LastVParameter());
}

std::optional<double> OpenCascadeSurface::getGap(const Meshing::Point3D& point) const
{
    GeomAPI_ProjectPointOnSurf projector(toOpenCascadePoint(point), BRep_Tool::Surface(face_));
    if (projector.NbPoints() == 0) return std::nullopt;
    return projector.LowerDistance();
}

std::optional<Meshing::Point2D> OpenCascadeSurface::projectPointToUnderlyingSurface(
    const Meshing::Point3D& point) const
{
    Handle(Geom_Surface) geometricSurface = BRep_Tool::Surface(face_);
    if (geometricSurface.IsNull())
        return std::nullopt;

    gp_Pnt2d uv = getOrCreate(surfaceAnalyzer_, geometricSurface).ValueOfUV(toOpenCascadePoint(point), Precision::Confusion());
    return Meshing::Point2D(uv.X(), uv.Y());
}

std::optional<Meshing::Point2D> OpenCascadeSurface::projectPointToUnderlyingSurface(
    const Meshing::Point3D& point,
    const Meshing::Point2D& seedUV) const
{
    Handle(Geom_Surface) geometricSurface = BRep_Tool::Surface(face_);
    if (geometricSurface.IsNull())
        return std::nullopt;

    gp_Pnt2d seed(seedUV.x(), seedUV.y());
    gp_Pnt2d uv = getOrCreate(surfaceAnalyzer_, geometricSurface).NextValueOfUV(seed, toOpenCascadePoint(point), Precision::Confusion());
    return Meshing::Point2D(uv.X(), uv.Y());
}

std::string OpenCascadeSurface::getId() const
{
    std::ostringstream stream;
    stream << "OpenCascadeSurface_" << std::hex << std::hash<TopoDS_Shape>{}(face_);
    return stream.str();
}

bool OpenCascadeSurface::isUVWithinTrimmedBoundary(double u, double v) const
{
    // Classify the UV point directly in parameter space. This avoids the
    // Extrema_GenExtPS surface-projection step that the 3D
    // BRepClass_FaceClassifier overload triggers for non-analytic surfaces
    // (Bezier, B-spline), which is O(extrema_grid²) per point; classifying in
    // UV works purely against the face's PCurves and needs no projection.
    auto state = getOrCreate(uvClassifier_, face_, Precision::PConfusion()).Perform(gp_Pnt2d(u, v));
    return state == TopAbs_IN || state == TopAbs_ON;
}

std::optional<std::vector<Common::BoundingBox2D>> OpenCascadeSurface::getTrimCurveBounds(double maximumUExtent,
                                                                                         double maximumVExtent) const
{
    auto trimCurves = collectTrimCurves(face_);
    if (!trimCurves || leavesOpening(*trimCurves, maximumUExtent, maximumVExtent)) return std::nullopt;

    // Reached only by a curve whose boxes do not shrink with its range; the box is then larger than asked for.
    constexpr int MAXIMUM_HALVINGS = 20;
    std::vector<Common::BoundingBox2D> bounds;
    for (auto& trimCurve : *trimCurves)
    {
        appendBounds(trimCurve, maximumUExtent, maximumVExtent, MAXIMUM_HALVINGS, bounds);
    }
    return bounds;
}

std::optional<SurfaceTriangulation> OpenCascadeSurface::triangulateTrimmedPatch(double deflection) const
{
    // BRepMesh stores its result on the face and its edges, which the face shares with the whole
    // solid. Meshing a copy keeps the CAD shape unwritten.
    auto copy = TopoDS::Face(BRepBuilderAPI_Copy(face_).Shape());
    BRepMesh_IncrementalMesh mesher(copy, deflection);

    // ReMesh (edge deflection tightened) and the reuse flags describe a complete mesh; the others a
    // partial or unreliable one.
    constexpr int DEFECT_FLAGS = IMeshData_OpenWire | IMeshData_SelfIntersectingWire | IMeshData_Failure |
                                 IMeshData_UnorientedWire | IMeshData_TooFewPoints | IMeshData_UserBreak;
    TopLoc_Location location;
    auto triangulation = BRep_Tool::Triangulation(copy, location);
    if (!mesher.IsDone() || (mesher.GetStatusFlags() & DEFECT_FLAGS) != 0 || triangulation.IsNull() ||
        triangulation->NbTriangles() == 0 || !triangulation->HasUVNodes())
    {
        spdlog::warn("OpenCascadeSurface: BRepMesh could not triangulate {} at deflection {} (status {:#x})",
                     getId(), deflection, mesher.GetStatusFlags());
        return std::nullopt;
    }
    return toSurfaceTriangulation(*triangulation, location);
}

} // namespace Geometry3D

namespace
{

template <typename T, typename... Arguments>
T& getOrCreate(std::unique_ptr<T>& cache, Arguments&&... arguments)
{
    if (!cache) cache = std::make_unique<T>(std::forward<Arguments>(arguments)...);
    return *cache;
}

// Nullopt when an edge has no curve in the parameter plane, or an unbounded one. The explorer visits a
// seam edge once per side, each with its own curve.
std::optional<std::vector<TrimCurve>> collectTrimCurves(const TopoDS_Face& face)
{
    std::vector<TrimCurve> trimCurves;
    for (TopExp_Explorer explorer(face, TopAbs_EDGE); explorer.More(); explorer.Next())
    {
        TrimCurve trimCurve;
        trimCurve.curve = BRep_Tool::CurveOnSurface(TopoDS::Edge(explorer.Current()), face, trimCurve.first,
                                                    trimCurve.last);
        if (trimCurve.curve.IsNull() || Precision::IsInfinite(trimCurve.first) ||
            Precision::IsInfinite(trimCurve.last))
        {
            return std::nullopt;
        }
        trimCurves.push_back(trimCurve);
    }
    return trimCurves;
}

// Whether some curve end has no other curve end, its own curve's included, within the two extents.
bool leavesOpening(const std::vector<TrimCurve>& trimCurves, double maximumUExtent, double maximumVExtent)
{
    std::vector<gp_Pnt2d> ends;
    for (auto& trimCurve : trimCurves)
    {
        ends.push_back(trimCurve.curve->Value(trimCurve.first));
        ends.push_back(trimCurve.curve->Value(trimCurve.last));
    }

    for (size_t end = 0; end < ends.size(); ++end)
    {
        bool hasNeighbour = false;
        for (size_t other = 0; other < ends.size() && !hasNeighbour; ++other)
        {
            hasNeighbour = other != end && std::abs(ends[end].X() - ends[other].X()) <= maximumUExtent &&
                           std::abs(ends[end].Y() - ends[other].Y()) <= maximumVExtent;
        }
        if (!hasNeighbour) return true;
    }
    return false;
}

// Halves the curve only while its box is too large in both directions: a long, thin box along an
// axis-parallel line is as tight as its halves together.
void appendBounds(const TrimCurve& trimCurve, double maximumUExtent, double maximumVExtent, int remainingHalvings,
                  std::vector<Common::BoundingBox2D>& bounds)
{
    Bnd_Box2d box;
    BndLib_Add2dCurve::Add(trimCurve.curve, trimCurve.first, trimCurve.last, 0.0, box);
    double uMin = 0.0;
    double vMin = 0.0;
    double uMax = 0.0;
    double vMax = 0.0;
    box.Get(uMin, vMin, uMax, vMax);

    if (remainingHalvings == 0 || uMax - uMin <= maximumUExtent || vMax - vMin <= maximumVExtent)
    {
        bounds.emplace_back(uMin, uMax, vMin, vMax);
        return;
    }
    auto middle = 0.5 * (trimCurve.first + trimCurve.last);
    appendBounds({trimCurve.curve, trimCurve.first, middle}, maximumUExtent, maximumVExtent, remainingHalvings - 1,
                 bounds);
    appendBounds({trimCurve.curve, middle, trimCurve.last}, maximumUExtent, maximumVExtent, remainingHalvings - 1,
                 bounds);
}

gp_Pnt toOpenCascadePoint(const Meshing::Point3D& point)
{
    return gp_Pnt(point.x(), point.y(), point.z());
}

// Poly_Triangulation numbers its nodes and triangles from 1; the result numbers them from 0.
Geometry3D::SurfaceTriangulation toSurfaceTriangulation(const Poly_Triangulation& triangulation,
                                                        const TopLoc_Location& location)
{
    Geometry3D::SurfaceTriangulation result;
    auto& transformation = location.Transformation();
    for (int node = 1; node <= triangulation.NbNodes(); ++node)
    {
        auto point = triangulation.Node(node).Transformed(transformation);
        auto parameters = triangulation.UVNode(node);
        result.points.emplace_back(point.X(), point.Y(), point.Z());
        result.parameters.emplace_back(parameters.X(), parameters.Y());
    }
    for (int triangle = 1; triangle <= triangulation.NbTriangles(); ++triangle)
    {
        int node0 = 0;
        int node1 = 0;
        int node2 = 0;
        triangulation.Triangle(triangle).Get(node0, node1, node2);
        result.triangles.push_back({static_cast<size_t>(node0 - 1), static_cast<size_t>(node1 - 1),
                                    static_cast<size_t>(node2 - 1)});
    }
    return result;
}

} // namespace
