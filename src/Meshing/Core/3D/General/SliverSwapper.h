#pragma once

namespace Meshing
{
struct SurfaceMesh3DQualitySettings;
struct VolumeMesh3D;
} // namespace Meshing

namespace Meshing
{

/**
 * @brief Removes slivers from a tetrahedral mesh by changing its connectivity,
 * with every node and boundary triangle fixed.
 *
 * The connectivity counterpart of SliverPerturber, for the slivers it cannot
 * reach because all their vertices are fixed: an interior edge of a sliver is
 * removed by retriangulating the ring of tetrahedra around it, and an interior
 * face is replaced by a 2-3 flip (TetWild §3.2; Freitag and Ollivier-Gooch
 * 1997). An edge or face of a boundary triangle is never swapped.
 *
 * Nothing is random and every loop follows element order, so the result is
 * reproducible on any platform.
 */
class SliverSwapper
{
public:
    /// Swaps away the tetrahedra whose smallest dihedral angle is below
    /// quality.sliverDihedralAngleDegrees, worst first, for at most
    /// quality.sliverSwapPasses passes. Does nothing if either is 0.
    static void swap(VolumeMesh3D& mesh, const SurfaceMesh3DQualitySettings& quality);
};

} // namespace Meshing
