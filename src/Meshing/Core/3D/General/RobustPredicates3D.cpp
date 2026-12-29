#include "Meshing/Core/3D/General/RobustPredicates3D.h"
#include "Meshing/Core/3D/General/OrientationDeterminant3D.h"

namespace Meshing
{

namespace
{

bool areCertainAndEqual(int sign0, int sign1);
bool areCertainAndDifferent(int sign0, int sign1);
int halfOpenPlaneSide(int orientationSign);

} // namespace

int RobustPredicates3D::orientationSign(const Point3D& point0,
                                        const Point3D& point1,
                                        const Point3D& point2,
                                        const Point3D& point3)
{
    return OrientationDeterminant3D::sign(point0, point1, point2, point3);
}

bool RobustPredicates3D::segmentCrossesTriangle(const Point3D& segmentStart,
                                                const Point3D& segmentEnd,
                                                const Point3D& vertex0,
                                                const Point3D& vertex1,
                                                const Point3D& vertex2)
{
    auto fastStart = OrientationDeterminant3D::fast(vertex0, vertex1, vertex2, segmentStart);
    auto fastEnd = OrientationDeterminant3D::fast(vertex0, vertex1, vertex2, segmentEnd);
    int certainStart = OrientationDeterminant3D::certainSign(fastStart);
    int certainEnd = OrientationDeterminant3D::certainSign(fastEnd);
    if (areCertainAndEqual(certainStart, certainEnd)) return false;

    auto fastEdge01 = OrientationDeterminant3D::fast(segmentStart, segmentEnd, vertex0, vertex1);
    auto fastEdge12 = OrientationDeterminant3D::fast(segmentStart, segmentEnd, vertex1, vertex2);
    auto fastEdge20 = OrientationDeterminant3D::fast(segmentStart, segmentEnd, vertex2, vertex0);
    int certainEdge01 = OrientationDeterminant3D::certainSign(fastEdge01);
    int certainEdge12 = OrientationDeterminant3D::certainSign(fastEdge12);
    int certainEdge20 = OrientationDeterminant3D::certainSign(fastEdge20);

    // A crossing needs all three edge signs equal, so two that differ rule it
    // out. Dual edges often end in the plane of a planar face, where only exact
    // arithmetic tells the plane sides apart. Most of them miss the triangle by
    // far, which the edges show without it (OPE-213).
    if (areCertainAndDifferent(certainEdge01, certainEdge12) || areCertainAndDifferent(certainEdge12, certainEdge20) ||
        areCertainAndDifferent(certainEdge20, certainEdge01))
    {
        return false;
    }

    // The segment's ends must be on opposite sides of the triangle's plane,
    // an end lying in it counting as on its positive side. Equal sides also
    // reject the coplanar case.
    int startSide =
        halfOpenPlaneSide(OrientationDeterminant3D::sign(fastStart, vertex0, vertex1, vertex2, segmentStart));
    int endSide = halfOpenPlaneSide(OrientationDeterminant3D::sign(fastEnd, vertex0, vertex1, vertex2, segmentEnd));
    if (startSide == endSide) return false;

    // The plane crossing point (never computed explicitly) is inside the
    // triangle iff the segment passes the same side of all 3 edges, taken in
    // a consistent winding order around the triangle -- i.e. these three
    // orientation tests all agree in sign. Any of them landing on exactly 0
    // means the crossing touches an edge or vertex rather than the
    // triangle's interior, so it's rejected rather than treated as a match.
    int edge01 = OrientationDeterminant3D::sign(fastEdge01, segmentStart, segmentEnd, vertex0, vertex1);
    int edge12 = OrientationDeterminant3D::sign(fastEdge12, segmentStart, segmentEnd, vertex1, vertex2);
    int edge20 = OrientationDeterminant3D::sign(fastEdge20, segmentStart, segmentEnd, vertex2, vertex0);
    return edge01 != 0 && edge01 == edge12 && edge12 == edge20;
}

namespace
{

// A sign of 0 is OrientationDeterminant3D::certainSign's "not certain".
bool areCertainAndEqual(int sign0, int sign1)
{
    return sign0 != 0 && sign0 == sign1;
}

bool areCertainAndDifferent(int sign0, int sign1)
{
    return sign0 * sign1 < 0;
}

// The side of the triangle's plane a point of this orientation lies on, a point exactly in the
// plane counting as on the positive side. A dual edge can end at an orthocenter that lies on a
// planar face to within rounding -- the exact one may be closer than one ulp -- and every face
// around it then has a dual edge ending there. Assigning the end one side decides all of them
// consistently, so exactly the faces whose other end lies opposite are crossed (OPE-214).
int halfOpenPlaneSide(int orientationSign)
{
    return orientationSign < 0 ? -1 : 1;
}

} // namespace

} // namespace Meshing
