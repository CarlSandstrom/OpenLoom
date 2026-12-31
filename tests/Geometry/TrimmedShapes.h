#pragma once

#include <Geom2d_BSplineCurve.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Pnt2d.hxx>

/// Shapes for the tests of trim curves and trim classification.
namespace TestSupport
{

/// The box [0, 10] x [0, 10] x [0, 4] with a hole of radius 2 through it along z.
TopoDS_Shape makeBoxWithHole();

/// The square [0, 10] x [0, 10] of the plane z = 0, whose last side stops short of the first corner
/// by gap, so its outline does not close.
TopoDS_Face makeOpenSquareFace(double gap);

/// makeOpenSquareFace() with the last 0.1 of outline on either side of the gap split off as an edge
/// of its own.
TopoDS_Face makeOpenSquareFaceWithShortEndEdges(double gap);

/// The square [0, 10] x [0, 10] of the plane z = 0, whose sides meet but share no vertices.
TopoDS_Face makeSquareFaceWithUnconnectedSides();

/// The square [0, 10] x [0, 10] of the plane z = 0 with a slit in it: an inner outline of two
/// coincident lines.
TopoDS_Face makeSquareFaceWithSlit();

/// A cylinder of radius 1 wound into a slanted band: a parallelogram in the parameter plane, 4 high.
/// At every height it spans 6 in u, less than one turn, but its whole u range is 7.5, more than one.
TopoDS_Face makeSlantedBandFace();

/// The closed periodic B-spline of period [0, 1] whose eight poles lie on an ellipse.
Handle(Geom2d_BSplineCurve) makePeriodicSpline(const gp_Pnt2d& centre, double uRadius, double vRadius);

/// The plane z = 0 inside a closed periodic B-spline about 10 x 6 across, split into two edges, one
/// of which runs across the curve's start point.
TopoDS_Face makeFaceInsidePeriodicSpline();

} // namespace TestSupport
