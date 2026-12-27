#pragma once

#include "Common/Types.h"
#include <array>
#include <optional>
#include <vector>

namespace Meshing
{

class MeshData3D;
class TetrahedronElement;
class TriangleElement;

/// Helper that provides geometric computations for 3D mesh elements requiring node coordinates.
class ElementGeometry3D
{
public:
    explicit ElementGeometry3D(const MeshData3D& mesh);

    /// The weighted circumcenter (orthocenter) of a tetrahedral element: the
    /// point with equal power distance |x - p|^2 - w to all four weighted
    /// vertices. In a regular triangulation this, not the circumcenter, is the
    /// element's vertex of the dual power diagram. Equals the circumcenter
    /// when every weight is 0. Computed in floating point when a rounding
    /// error bound certifies the result, and with exact determinants
    /// otherwise, so even a sliver's orthocenter is accurate and on the
    /// correct side of any surface its vertices lie on (OPE-214). An exactly
    /// flat
    /// tetrahedron gets the equal-power point in its plane; nullopt only when
    /// three of its vertices are collinear.
    std::optional<Point3D> computeOrthocenter(const TetrahedronElement& element) const;

    /// The weighted circumcenter of a triangle: the point in its plane with
    /// equal power distance to all three weighted vertices. It lies on the
    /// line carrying the triangle's dual power-diagram edge. Returns nullopt
    /// if the triangle is degenerate.
    std::optional<Point3D> computeOrthocenter(const TriangleElement& element) const;

    /// The smallest of a tetrahedron's six dihedral angles, in degrees: 0
    /// for a flat one. Slivers have well-shaped faces and a radius-edge
    /// ratio near the ideal, so this is the measure that finds them.
    static double computeMinimumDihedralAngle(const std::array<Point3D, 4>& points);

    /// The same, for a tetrahedron given as node ids into nodes.
    static double computeMinimumDihedralAngle(const std::array<NodeId, 4>& tetrahedron,
                                              const std::vector<Point3D>& nodes);

    /// The smallest of a triangle's three interior angles, in degrees.
    static double computeMinimumTriangleAngle(const std::array<Point3D, 3>& points);

    /// The same, for a triangle given as node ids into nodes.
    static double computeMinimumTriangleAngle(const std::array<NodeId, 3>& triangle, const std::vector<Point3D>& nodes);

    /// The angle in degrees between two triangles about their shared edge,
    /// each given by its third vertex: 0 when they are folded flat onto each
    /// other, 180 when they continue each other. 0 when either is degenerate.
    static double computeDihedralAngle(const Point3D& edgeStart,
                                       const Point3D& edgeEnd,
                                       const Point3D& apex0,
                                       const Point3D& apex1);

private:
    const MeshData3D& mesh_;
};

} // namespace Meshing
