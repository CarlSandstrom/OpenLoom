#pragma once

#include <TopoDS_Shape.hxx>

#include <vector>

/// Solids with faces that lie on each other.
namespace TestSupport
{

/// A 10 x 10 x 10 box with a slit of zero thickness at each of slitPositions
/// along x, from the top down to half its height and right through its depth.
TopoDS_Shape makeSlitBox(const std::vector<double>& slitPositions);

/// Two solids: a 3 x 3 x 3 box standing on the middle of a 10 x 10 x 10 one.
TopoDS_Shape makeBoxStandingOnLargerBox();

/// Two solids: two 10 x 10 x 10 boxes, one on top of the other.
TopoDS_Shape makeStackedEqualBoxes();

/// The stacked boxes sewn together: the two faces between them remain, and
/// share all their edges.
TopoDS_Shape makeSewnStackedBoxes();

/// The stacked boxes glued together: both solids hold the same face.
TopoDS_Shape makeGluedStackedBoxes();

} // namespace TestSupport
