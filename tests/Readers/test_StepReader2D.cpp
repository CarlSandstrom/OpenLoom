#include "Common/Exceptions/GeometryException.h"
#include "Readers/OpenCascade/StepReader2D.h"

#include <gtest/gtest.h>
#include <string>

// OpenCASCADE's own validity check dereferences null on a B-spline surface
// with no knots; the reader must turn that into an exception.
TEST(StepReader2DTest, ThrowsOnAnEmptyBSplineSurface)
{
    std::string filePath = std::string(OPENLOOM_SOURCE_DIR) + "/tests/Readers/EmptyBSplineSurface.stp";

    EXPECT_THROW(Readers::StepReader2D reader(filePath), OpenLoom::GeometryException);
}

TEST(StepReader2DTest, ReadsARectangleWithAHole)
{
    std::string filePath = std::string(OPENLOOM_SOURCE_DIR) + "/src/Examples/2D/STEP/RectangleWithHole.step";

    Readers::StepReader2D reader(filePath);

    EXPECT_EQ(reader.getTopology().getHoleEdgeLoops().size(), 1);
}
