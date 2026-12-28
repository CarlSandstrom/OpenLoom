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

} // namespace TestSupport
