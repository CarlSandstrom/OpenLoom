#include "StepReader3D.h"

#include "Readers/OpenCascade/StepShapeReading.h"

using namespace Readers;

StepReader3D::StepReader3D(const std::string& filePath) :
    shape_(readStepShape(filePath))
{
}

const TopoDS_Shape& StepReader3D::getShape() const
{
    return shape_;
}
