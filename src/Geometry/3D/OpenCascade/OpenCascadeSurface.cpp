#include "OpenCascadeSurface.h"
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRep_Tool.hxx>
#include <BndLib_Add2dCurve.hxx>
#include <Bnd_Box2d.hxx>
#include <Geom2dAdaptor_Curve.hxx>
#include <Geom2dInt_Geom2dCurveTool.hxx>
#include <Geom2d_Curve.hxx>
#include <Geom2d_TrimmedCurve.hxx>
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
#include <TopoDS_Edge.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Wire.hxx>
#include <algorithm>
#include <cmath>
#include <functional>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Vec.hxx>
#include <spdlog/spdlog.h>
#include <sstream>
#include <tuple>
#include <utility>

namespace
{
// The part of a curve in a face's parameter plane that one edge of the face follows.
struct TrimCurve
{
    Handle(Geom2d_Curve) curve;
    double firstParameter = 0.0;
    double lastParameter = 0.0;
    bool isReversed = false; // the outline runs from lastParameter to firstParameter
};

template <typename T, typename... Arguments>
T& getOrCreate(std::unique_ptr<T>& cache, Arguments&&... arguments);
Common::BoundingBox2D computeParameterBounds(const TopoDS_Face& face, const BRepAdaptor_Surface& surface);
Common::BoundingBox2D computeWideningLimits(const TopoDS_Face& face, const BRepAdaptor_Surface& surface);
std::pair<double, double> computePeriodicWideningLimits(double firstParameter, double lastParameter, double period);
Common::BoundingBox2D clampTo(const Common::BoundingBox2D& limits, const Common::BoundingBox2D& box);
Common::BoundingBox2D widenToCover(const Common::BoundingBox2D& bounds, const Common::BoundingBox2D& box);
std::optional<TrimCurve> findTrimCurve(const TopoDS_Edge& edge, const TopoDS_Face& face);
std::optional<std::vector<TrimCurve>> walkOutline(const TopoDS_Wire& outline, const TopoDS_Face& face);
bool isTooCoarseForPolygon(const std::vector<TrimCurve>& outline);
bool leavesOpening(const std::vector<TrimCurve>& outline, double maximumUExtent, double maximumVExtent);
std::vector<TrimCurve> splitAtPeriod(const TrimCurve& trimCurve);
Common::BoundingBox2D computeBoundingBox(const TrimCurve& trimCurve);
void appendBounds(const TrimCurve& trimCurve, double maximumUExtent, double maximumVExtent, int remainingHalvings,
                  std::vector<Common::BoundingBox2D>& bounds);
std::vector<Common::BoundingBox2D> addPeriodicCopies(const std::vector<Common::BoundingBox2D>& boxes,
                                                     const BRepAdaptor_Surface& surface);
std::vector<double> periodShifts(double boxMinimum, double boxMaximum, double minimum, double maximum, double period);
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
    if (!parameterBounds_) parameterBounds_ = computeParameterBounds(face_, getOrCreate(surfaceAdaptor_, face_));
    return *parameterBounds_;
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
    // Bounds the number of boxes; a curve that needs more halvings gets larger boxes than asked for.
    constexpr int MAXIMUM_HALVINGS = 20;

    // The orientation the classifier walks the face in.
    auto face = TopoDS::Face(face_.Oriented(TopAbs_FORWARD));
    std::vector<Common::BoundingBox2D> bounds;
    for (TopExp_Explorer explorer(face, TopAbs_WIRE); explorer.More(); explorer.Next())
    {
        auto outline = walkOutline(TopoDS::Wire(explorer.Current()), face);
        if (!outline || isTooCoarseForPolygon(*outline) ||
            leavesOpening(*outline, maximumUExtent, maximumVExtent))
        {
            return std::nullopt;
        }

        for (auto& trimCurve : *outline)
        {
            for (auto& piece : splitAtPeriod(trimCurve))
            {
                appendBounds(piece, maximumUExtent, maximumVExtent, MAXIMUM_HALVINGS, bounds);
            }
        }
    }
    return addPeriodicCopies(bounds, getOrCreate(surfaceAdaptor_, face_));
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

// The adaptor's bounds, widened to cover the trim curves that leave the first period of their spline:
// the adaptor misses part of those. The adaptor bounds every other curve by the same box as here, so
// such a curve widens nothing.
Common::BoundingBox2D computeParameterBounds(const TopoDS_Face& face, const BRepAdaptor_Surface& surface)
{
    Common::BoundingBox2D bounds(surface.FirstUParameter(), surface.LastUParameter(), surface.FirstVParameter(),
                                 surface.LastVParameter());
    auto limits = computeWideningLimits(face, surface);

    for (TopExp_Explorer explorer(face, TopAbs_EDGE); explorer.More(); explorer.Next())
    {
        // Without a trim curve there is nothing to widen for.
        auto trimCurve = findTrimCurve(TopoDS::Edge(explorer.Current()), face);
        if (!trimCurve) continue;

        for (auto& piece : splitAtPeriod(*trimCurve))
        {
            // A range that passes the period by a rounding error leaves a piece without length, whose
            // box can still be as wide as a whole knot span.
            if (piece.lastParameter - piece.firstParameter <= Precision::PConfusion()) continue;
            bounds = widenToCover(bounds, clampTo(limits, computeBoundingBox(piece)));
        }
    }
    return bounds;
}

// How far the parameter bounds may be widened. The box of a spline holds its poles, which can lie
// where the untrimmed surface does not exist, or past a full turn that the adaptor's bounds already
// cover: wider bounds would then hide that the turn closes.
Common::BoundingBox2D computeWideningLimits(const TopoDS_Face& face, const BRepAdaptor_Surface& surface)
{
    double uMin = 0.0;
    double uMax = 0.0;
    double vMin = 0.0;
    double vMax = 0.0;
    BRep_Tool::Surface(face)->Bounds(uMin, uMax, vMin, vMax);
    if (surface.IsUPeriodic())
    {
        std::tie(uMin, uMax) =
            computePeriodicWideningLimits(surface.FirstUParameter(), surface.LastUParameter(), surface.UPeriod());
    }
    if (surface.IsVPeriodic())
    {
        std::tie(vMin, vMax) =
            computePeriodicWideningLimits(surface.FirstVParameter(), surface.LastVParameter(), surface.VPeriod());
    }
    return Common::BoundingBox2D(uMin, uMax, vMin, vMax);
}

// A full turn keeps its bounds; anything less may widen freely. A turn from a CAD file can be short by a
// rounding error and still close. The tolerated gap is wider than any such error; the cost is that a gap
// this narrow is never covered.
std::pair<double, double> computePeriodicWideningLimits(double firstParameter, double lastParameter, double period)
{
    constexpr double MAXIMUM_MISSING_FRACTION = 1e-4;
    if (lastParameter - firstParameter >= (1.0 - MAXIMUM_MISSING_FRACTION) * period)
    {
        return {firstParameter, lastParameter};
    }
    return {-Precision::Infinite(), Precision::Infinite()};
}

Common::BoundingBox2D clampTo(const Common::BoundingBox2D& limits, const Common::BoundingBox2D& box)
{
    return Common::BoundingBox2D(std::max(box.getUMin(), limits.getUMin()), std::min(box.getUMax(), limits.getUMax()),
                                 std::max(box.getVMin(), limits.getVMin()), std::min(box.getVMax(), limits.getVMax()));
}

// Moves only the sides the box passes by more than a rounding error.
Common::BoundingBox2D widenToCover(const Common::BoundingBox2D& bounds, const Common::BoundingBox2D& box)
{
    auto tolerance = Precision::PConfusion();
    return Common::BoundingBox2D(
        box.getUMin() < bounds.getUMin() - tolerance ? box.getUMin() : bounds.getUMin(),
        box.getUMax() > bounds.getUMax() + tolerance ? box.getUMax() : bounds.getUMax(),
        box.getVMin() < bounds.getVMin() - tolerance ? box.getVMin() : bounds.getVMin(),
        box.getVMax() > bounds.getVMax() + tolerance ? box.getVMax() : bounds.getVMax());
}

// Nullopt when the edge has no curve in the parameter plane, or an unbounded one.
std::optional<TrimCurve> findTrimCurve(const TopoDS_Edge& edge, const TopoDS_Face& face)
{
    TrimCurve trimCurve;
    trimCurve.curve = BRep_Tool::CurveOnSurface(edge, face, trimCurve.firstParameter, trimCurve.lastParameter);
    trimCurve.isReversed = edge.Orientation() == TopAbs_REVERSED;
    if (trimCurve.curve.IsNull() || Precision::IsInfinite(trimCurve.firstParameter) ||
        Precision::IsInfinite(trimCurve.lastParameter))
    {
        return std::nullopt;
    }
    return trimCurve;
}

// The trim curves in the order the outline runs through them. Nullopt when an edge has no usable trim
// curve, or when the edges do not connect into one walk: the classifier then casts a ray instead of
// using the outline, and the ray can slip through between two edges.
std::optional<std::vector<TrimCurve>> walkOutline(const TopoDS_Wire& outline, const TopoDS_Face& face)
{
    std::vector<TrimCurve> trimCurves;
    for (BRepTools_WireExplorer explorer(outline, face); explorer.More(); explorer.Next())
    {
        auto trimCurve = findTrimCurve(explorer.Current(), face);
        if (!trimCurve) return std::nullopt;
        trimCurves.push_back(*trimCurve);
    }

    size_t edgeCount = 0;
    for (TopExp_Explorer explorer(outline, TopAbs_EDGE); explorer.More(); explorer.Next())
    {
        ++edgeCount;
    }
    if (trimCurves.size() != edgeCount) return std::nullopt;
    return trimCurves;
}

// Whether the classifier samples too few points on the outline to make a polygon of it, as on a slit
// of two coincident lines. It then casts a ray for the whole face.
bool isTooCoarseForPolygon(const std::vector<TrimCurve>& outline)
{
    constexpr int MAXIMUM_POINTS_WITHOUT_POLYGON = 3;
    int pointCount = 1; // consecutive curves share a point
    for (auto& trimCurve : outline)
    {
        Geom2dAdaptor_Curve adaptor(trimCurve.curve, trimCurve.firstParameter, trimCurve.lastParameter);
        pointCount += Geom2dInt_Geom2dCurveTool::NbSamples(adaptor) - 1;
    }
    return pointCount <= MAXIMUM_POINTS_WITHOUT_POLYGON;
}

// Whether the outline jumps by more than either extent between one curve and the next, the last and
// the first included. The classifier bridges a jump with a line no curve follows.
bool leavesOpening(const std::vector<TrimCurve>& outline, double maximumUExtent, double maximumVExtent)
{
    for (size_t index = 0; index < outline.size(); ++index)
    {
        auto& current = outline[index];
        auto& next = outline[(index + 1) % outline.size()];
        auto end = current.curve->Value(current.isReversed ? current.firstParameter : current.lastParameter);
        auto start = next.curve->Value(next.isReversed ? next.lastParameter : next.firstParameter);
        if (std::abs(end.X() - start.X()) > maximumUExtent || std::abs(end.Y() - start.Y()) > maximumVExtent)
        {
            return true;
        }
    }
    return false;
}

// The parts of a periodic curve within its first period, which is all BndLib_Add2dCurve bounds
// correctly; any other curve unchanged.
std::vector<TrimCurve> splitAtPeriod(const TrimCurve& trimCurve)
{
    auto curve = trimCurve.curve;
    if (auto trimmed = Handle(Geom2d_TrimmedCurve)::DownCast(curve); !trimmed.IsNull()) curve = trimmed->BasisCurve();
    if (!curve->IsPeriodic()) return {trimCurve};

    auto period = curve->Period();
    auto periodStart = curve->FirstParameter();
    auto periodEnd = periodStart + period;
    auto shift = period * std::floor((trimCurve.firstParameter - periodStart) / period);
    auto first = trimCurve.firstParameter - shift;
    auto last = trimCurve.lastParameter - shift;
    if (last <= periodEnd) return {{curve, first, last, trimCurve.isReversed}};
    return {{curve, first, periodEnd, trimCurve.isReversed}, {curve, periodStart, last - period, trimCurve.isReversed}};
}

// A periodic curve must lie within its first period; splitAtPeriod() makes such pieces.
Common::BoundingBox2D computeBoundingBox(const TrimCurve& trimCurve)
{
    Bnd_Box2d box;
    BndLib_Add2dCurve::Add(trimCurve.curve, trimCurve.firstParameter, trimCurve.lastParameter, 0.0, box);
    double uMin = 0.0;
    double vMin = 0.0;
    double uMax = 0.0;
    double vMax = 0.0;
    box.Get(uMin, vMin, uMax, vMax);
    return Common::BoundingBox2D(uMin, uMax, vMin, vMax);
}

// Halves the curve only while its box is too large in both directions: a long, thin box along an
// axis-parallel line is as tight as its halves together.
void appendBounds(const TrimCurve& trimCurve, double maximumUExtent, double maximumVExtent, int remainingHalvings,
                  std::vector<Common::BoundingBox2D>& bounds)
{
    auto box = computeBoundingBox(trimCurve);
    if (remainingHalvings == 0 || box.getUMax() - box.getUMin() <= maximumUExtent ||
        box.getVMax() - box.getVMin() <= maximumVExtent)
    {
        bounds.push_back(box);
        return;
    }
    auto middle = 0.5 * (trimCurve.firstParameter + trimCurve.lastParameter);
    appendBounds({trimCurve.curve, trimCurve.firstParameter, middle, trimCurve.isReversed}, maximumUExtent, maximumVExtent, remainingHalvings - 1,
                 bounds);
    appendBounds({trimCurve.curve, middle, trimCurve.lastParameter, trimCurve.isReversed}, maximumUExtent, maximumVExtent, remainingHalvings - 1,
                 bounds);
}

// The classifier also tries a point a whole number of periods away, so its answer changes along the
// shifted copies of the trim curves as well.
std::vector<Common::BoundingBox2D> addPeriodicCopies(const std::vector<Common::BoundingBox2D>& boxes,
                                                     const BRepAdaptor_Surface& surface)
{
    auto uPeriod = surface.IsUPeriodic() ? surface.UPeriod() : 0.0;
    auto vPeriod = surface.IsVPeriodic() ? surface.VPeriod() : 0.0;

    std::vector<Common::BoundingBox2D> copies;
    for (auto& box : boxes)
    {
        auto vShifts = periodShifts(box.getVMin(), box.getVMax(), surface.FirstVParameter(), surface.LastVParameter(),
                                    vPeriod);
        for (auto uShift : periodShifts(box.getUMin(), box.getUMax(), surface.FirstUParameter(),
                                        surface.LastUParameter(), uPeriod))
        {
            for (auto vShift : vShifts)
            {
                copies.emplace_back(box.getUMin() + uShift, box.getUMax() + uShift, box.getVMin() + vShift,
                                    box.getVMax() + vShift);
            }
        }
    }
    return copies;
}

// The multiples of period that bring [boxMinimum, boxMaximum] to within one period of
// [minimum, maximum]; just 0 when there is no period.
std::vector<double> periodShifts(double boxMinimum, double boxMaximum, double minimum, double maximum, double period)
{
    if (period <= 0.0) return {0.0};

    std::vector<double> shifts;
    auto lastTurn = std::floor((maximum + period - boxMinimum) / period);
    for (auto turn = std::ceil((minimum - period - boxMaximum) / period); turn <= lastTurn; ++turn)
    {
        shifts.push_back(turn * period);
    }
    return shifts;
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
