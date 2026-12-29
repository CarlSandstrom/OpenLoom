#include <gtest/gtest.h>

#include "Common/Types.h"
#include "Meshing/Core/3D/General/RobustPredicates3D.h"

#include <array>
#include <cmath>
#include <vector>

using namespace Meshing;

namespace
{
using Triangle = std::array<Point3D, 3>;

bool crossesByExactSigns(const Point3D& segmentStart, const Point3D& segmentEnd, const Triangle& triangle);
} // namespace

// ============================================================================
// orientationSign
// ============================================================================

TEST(RobustPredicates3DTest, OrientationSign_UnitTetrahedron_ReturnsConsistentNonzeroSign)
{
    // orientationSign's absolute sign convention (which winding counts as
    // "positive") isn't part of the contract — only that it's nonzero for a
    // genuine tetrahedron and consistent under vertex swaps (see next test).
    const Point3D p0(0.0, 0.0, 0.0);
    const Point3D p1(1.0, 0.0, 0.0);
    const Point3D p2(0.0, 1.0, 0.0);
    const Point3D p3(0.0, 0.0, 1.0);

    EXPECT_EQ(RobustPredicates3D::orientationSign(p0, p1, p2, p3), -1);
}

TEST(RobustPredicates3DTest, OrientationSign_SwappingTwoVertices_FlipsSign)
{
    const Point3D p0(0.0, 0.0, 0.0);
    const Point3D p1(1.0, 0.0, 0.0);
    const Point3D p2(0.0, 1.0, 0.0);
    const Point3D p3(0.0, 0.0, 1.0);

    EXPECT_EQ(RobustPredicates3D::orientationSign(p1, p0, p2, p3), 1);
}

TEST(RobustPredicates3DTest, OrientationSign_CoplanarPoints_ReturnsZero)
{
    const Point3D p0(0.0, 0.0, 0.0);
    const Point3D p1(1.0, 0.0, 0.0);
    const Point3D p2(0.0, 1.0, 0.0);
    const Point3D p3(1.0, 1.0, 0.0); // same z=0 plane as the other three

    EXPECT_EQ(RobustPredicates3D::orientationSign(p0, p1, p2, p3), 0);
}

// ============================================================================
// segmentCrossesTriangle (OPE-169)
// ============================================================================

TEST(RobustPredicates3DTest, SegmentCrossesTriangle_ThroughInterior_ReturnsTrue)
{
    const Point3D a(0.0, 0.0, 0.0);
    const Point3D b(1.0, 0.0, 0.0);
    const Point3D c(0.0, 1.0, 0.0);

    const Point3D p(0.2, 0.2, -1.0);
    const Point3D q(0.2, 0.2, 1.0);

    EXPECT_TRUE(RobustPredicates3D::segmentCrossesTriangle(p, q, a, b, c));
}

TEST(RobustPredicates3DTest, SegmentCrossesTriangle_PlaneCrossingOutsideTriangle_ReturnsFalse)
{
    // Crosses the triangle's plane (z=0) at (1.2, 1.2, 0), which is outside
    // the triangle (x+y > 1) even though the segment straddles the plane.
    const Point3D a(0.0, 0.0, 0.0);
    const Point3D b(1.0, 0.0, 0.0);
    const Point3D c(0.0, 1.0, 0.0);

    const Point3D p(0.2, 0.2, -1.0);
    const Point3D q(2.0, 2.0, 1.0);

    EXPECT_FALSE(RobustPredicates3D::segmentCrossesTriangle(p, q, a, b, c));
}

TEST(RobustPredicates3DTest, SegmentCrossesTriangle_BothEndpointsSameSide_ReturnsFalse)
{
    const Point3D a(0.0, 0.0, 0.0);
    const Point3D b(1.0, 0.0, 0.0);
    const Point3D c(0.0, 1.0, 0.0);

    const Point3D p(0.2, 0.2, 1.0);
    const Point3D q(0.2, 0.2, 2.0);

    EXPECT_FALSE(RobustPredicates3D::segmentCrossesTriangle(p, q, a, b, c));
}

TEST(RobustPredicates3DTest, SegmentCrossesTriangle_CoplanarSegment_ReturnsFalse)
{
    // Segment lies exactly in the triangle's own plane -- not a transversal
    // crossing, so this must not be reported as one.
    const Point3D a(0.0, 0.0, 0.0);
    const Point3D b(1.0, 0.0, 0.0);
    const Point3D c(0.0, 1.0, 0.0);

    const Point3D p(0.1, 0.1, 0.0);
    const Point3D q(0.3, 0.3, 0.0);

    EXPECT_FALSE(RobustPredicates3D::segmentCrossesTriangle(p, q, a, b, c));
}

// An end exactly in the plane counts as on its positive side -- for this
// counter-clockwise triangle seen from +z, the side below it. OPE-214: every
// face around an orthocenter lying on a planar face has a dual edge ending
// there; counting all of them as crossings restricted all four faces of a flat
// sliver, while one side per end restricts exactly two.
TEST(RobustPredicates3DTest, SegmentCrossesTriangle_EndInPlane_CountsAsOnThePositiveSide)
{
    const Point3D a(0.0, 0.0, 0.0);
    const Point3D b(1.0, 0.0, 0.0);
    const Point3D c(0.0, 1.0, 0.0);
    const Point3D endInPlane(0.2, 0.2, 0.0);

    EXPECT_EQ(RobustPredicates3D::orientationSign(a, b, c, Point3D(0.2, 0.2, -1.0)), 1);
    EXPECT_FALSE(RobustPredicates3D::segmentCrossesTriangle(endInPlane, Point3D(0.2, 0.2, -1.0), a, b, c));
    EXPECT_TRUE(RobustPredicates3D::segmentCrossesTriangle(endInPlane, Point3D(0.2, 0.2, 1.0), a, b, c));
    EXPECT_TRUE(RobustPredicates3D::segmentCrossesTriangle(Point3D(0.2, 0.2, 1.0), endInPlane, a, b, c));
}

TEST(RobustPredicates3DTest, SegmentCrossesTriangle_TouchesVertex_ReturnsFalse)
{
    // The plane crossing point coincides exactly with vertex a -- an edge
    // orientation test lands on exactly 0, which must be rejected rather
    // than treated as a match.
    const Point3D a(0.0, 0.0, 0.0);
    const Point3D b(1.0, 0.0, 0.0);
    const Point3D c(0.0, 1.0, 0.0);

    const Point3D p(0.0, 0.0, -1.0);
    const Point3D q(0.0, 0.0, 1.0);

    EXPECT_FALSE(RobustPredicates3D::segmentCrossesTriangle(p, q, a, b, c));
}

TEST(RobustPredicates3DTest, SegmentCrossesTriangle_ExtremelyLongSegment_StillExact)
{
    // A dual edge can end at the orthocentre of a nearly flat tetrahedron,
    // hundreds of units away from the triangle (OPE-169) --
    // the predicate must still resolve the crossing exactly rather than
    // drift with the endpoint's magnitude.
    const Point3D a(0.0, 0.0, 0.0);
    const Point3D b(1.0, 0.0, 0.0);
    const Point3D c(0.0, 1.0, 0.0);

    const Point3D p(0.2, 0.2, -1.0);
    const Point3D q(0.2, 0.2, 1000.0);

    EXPECT_TRUE(RobustPredicates3D::segmentCrossesTriangle(p, q, a, b, c));
}

// The signs decided early in plain double must be the exact ones. Every pair of
// lattice points is a segment. On the axis-aligned triangle they end exactly in
// the plane, inside and outside the triangle, pass through its edges and
// vertices, or lie in its plane; on the tilted one the same cases are off by
// rounding, and the third puts the segments in general position.
TEST(RobustPredicates3DTest, SegmentCrossesTriangle_MatchesTheExactSigns)
{
    std::array<Triangle, 3> triangles = {
        Triangle{Point3D(0.0, 0.0, 0.0), Point3D(1.0, 0.0, 0.0), Point3D(0.0, 1.0, 0.0)},
        Triangle{Point3D(0.0, 0.0, 0.1), Point3D(0.0, 1.0, 0.4), Point3D(1.0, 0.0, 0.8)},
        Triangle{Point3D(-0.13, 0.07, -0.41), Point3D(1.19, 0.23, 0.37), Point3D(0.31, 0.89, 0.11)}};

    std::vector<Point3D> points;
    for (double x : {-0.5, 0.0, 0.25, 0.5, 1.0})
    {
        for (double y : {-0.5, 0.0, 0.25, 0.5, 1.0})
        {
            double tiltedPlaneZ = 0.1 + 0.7 * x + 0.3 * y;
            for (double offset : {-1.0, 0.0, 1.0})
            {
                points.emplace_back(x, y, offset);
                points.emplace_back(x, y, tiltedPlaneZ + offset);
            }
        }
    }

    int crossingCount = 0;
    int missCount = 0;
    for (auto& triangle : triangles)
    {
        for (auto& start : points)
        {
            for (auto& end : points)
            {
                bool expected = crossesByExactSigns(start, end, triangle);
                ASSERT_EQ(RobustPredicates3D::segmentCrossesTriangle(start, end, triangle[0], triangle[1], triangle[2]),
                          expected)
                    << "segment (" << start.transpose() << ") to (" << end.transpose() << "), triangle at ("
                    << triangle[0].transpose() << ")";
                if (expected)
                    ++crossingCount;
                else
                    ++missCount;
            }
        }
    }
    EXPECT_GT(crossingCount, 0);
    EXPECT_GT(missCount, 0);
}

namespace
{

bool crossesByExactSigns(const Point3D& segmentStart, const Point3D& segmentEnd, const Triangle& triangle)
{
    auto& [vertex0, vertex1, vertex2] = triangle;
    bool startIsNegative = RobustPredicates3D::orientationSign(vertex0, vertex1, vertex2, segmentStart) < 0;
    bool endIsNegative = RobustPredicates3D::orientationSign(vertex0, vertex1, vertex2, segmentEnd) < 0;
    int edge01 = RobustPredicates3D::orientationSign(segmentStart, segmentEnd, vertex0, vertex1);
    int edge12 = RobustPredicates3D::orientationSign(segmentStart, segmentEnd, vertex1, vertex2);
    int edge20 = RobustPredicates3D::orientationSign(segmentStart, segmentEnd, vertex2, vertex0);
    return startIsNegative != endIsNegative && edge01 != 0 && edge01 == edge12 && edge12 == edge20;
}

} // namespace
