#pragma once

class TopoDS_Shape;

namespace TestSupport
{

inline constexpr double OFFSET_CYLINDERS_RADIUS = 2.0;
inline constexpr double OFFSET_CYLINDERS_LENGTH = 60.0;
inline constexpr double OFFSET_CYLINDERS_AXIS_OFFSET = 0.005;

/// Two solid cylinders along x, fused end to end at x = OFFSET_CYLINDERS_LENGTH,
/// the second axis offset by OFFSET_CYLINDERS_AXIS_OFFSET in y. It reproduces the
/// bore of Flanged_Housing.step at x = -170: the misaligned ends leave two
/// planar crescents, at most the offset wide, between the two lateral faces.
///
/// The proportions are chosen for run time, not to match the part (radius 87,
/// offset 0.0197). The protecting-ball floor is a fixed fraction of the
/// bounding-box diagonal, and the crescents force every curve ball down to it,
/// so the cost follows circumference / diagonal: a thin, long pair meshes in
/// seconds where the part's proportions take minutes. The crescents are 0.04
/// of the floor (0.02 on the part), and the model reports both missing faces
/// and surface mismatches without a composite.
TopoDS_Shape buildOffsetCylindersSolid();

} // namespace TestSupport
