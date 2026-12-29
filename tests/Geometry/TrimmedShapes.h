#pragma once

#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>

/// Shapes whose faces the trim tests share.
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

/// A cylinder of radius 1 wound into a slanted band: a parallelogram in the parameter plane, 4 high
/// and 6 wide, less than one turn, at any height. Its u range of 7.5 is more than a
/// turn, though, so u and u + 2 pi can both lie in it.
TopoDS_Face makeSlantedBandFace();

/// The plane z = 0 inside a closed periodic B-spline about 10 x 6 across, split into two edges, one
/// of which runs across the curve's start point.
TopoDS_Face makeFaceInsidePeriodicSpline();

} // namespace TestSupport
