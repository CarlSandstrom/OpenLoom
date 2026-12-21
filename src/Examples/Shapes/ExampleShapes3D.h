#pragma once

#include <TopoDS_Shape.hxx>

/// Solids the 3D examples mesh, shared where more than one example starts from
/// the same part.
namespace ExampleShapes3D
{

// M8 hex nut (metric standard, all dimensions in mm).
constexpr double HEX_NUT_ACROSS_FLATS = 13.0; // flat-to-flat width
constexpr double HEX_NUT_HEIGHT = 6.5;
constexpr double HEX_NUT_BORE_RADIUS = 4.0; // M8 bore, 8 mm diameter

/// The M8 hex nut: a hexagonal prism from z = 0 to HEX_NUT_HEIGHT, one flat
/// facing +X, minus a full-height cylindrical bore on the Z axis.
TopoDS_Shape buildHexNut();

/// buildZFoldPrism()'s dimensions.
constexpr double Z_FOLD_STRIP_LENGTH = 0.0132;
constexpr double Z_FOLD_ANGLE_DEGREES = 17.5;
constexpr double Z_FOLD_HEIGHT = 5.0;
constexpr double Z_FOLD_THICKNESS = 1.0;
constexpr double Z_FOLD_DEPTH = 2.0;
/// The minimum feature width to mesh it at: wider than the step between the
/// parallel faces.
constexpr double Z_FOLD_MINIMUM_FEATURE_WIDTH = 0.0573;

/// A prism along +X, Z_FOLD_DEPTH long, whose y-z profile has a Z in one
/// side. The face at y = 0 runs from z = -Z_FOLD_HEIGHT up to 0. There a
/// strip Z_FOLD_STRIP_LENGTH long runs back down, at Z_FOLD_ANGLE_DEGREES to
/// that face, to the next face, which runs up parallel to the first and
/// Z_FOLD_STRIP_LENGTH * sin(Z_FOLD_ANGLE_DEGREES) further out in y. The
/// dihedral angle at both folds is Z_FOLD_ANGLE_DEGREES, so the strip has no
/// flat neighbour to merge with.
TopoDS_Shape buildZFoldPrism();

} // namespace ExampleShapes3D
