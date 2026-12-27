#include <gtest/gtest.h>

#include "Common/Exceptions/GeometryException.h"
#include "Readers/OpenCascade/StepReader3D.h"

#include <string>

// OpenCASCADE's own validity check dereferences null on a B-spline surface
// with no knots; the reader must turn that into an exception (OPE-261).
TEST(StepReader3DTest, ThrowsOnAnEmptyBSplineSurface)
{
    std::string filePath = std::string(OPENLOOM_SOURCE_DIR) + "/tests/Readers/EmptyBSplineSurface.stp";

    EXPECT_THROW(Readers::StepReader3D reader(filePath), OpenLoom::GeometryException);
}
