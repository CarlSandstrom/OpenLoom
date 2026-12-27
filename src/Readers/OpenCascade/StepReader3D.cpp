#include "StepReader3D.h"

#include "Common/Exceptions/GeometryException.h"
#include <OSD.hxx>
#include <STEPControl_Reader.hxx>
#include <Standard_ErrorHandler.hxx>
#include <Standard_Failure.hxx>
#include <spdlog/spdlog.h>

using namespace Readers;

namespace
{
TopoDS_Shape readShape(const std::string& filePath);
}

StepReader3D::StepReader3D(const std::string& filePath)
{
    // A malformed entity can make OpenCASCADE dereference null while it reads
    // the file. Its signal handler turns that into a Standard_Failure instead
    // of killing the process; SetUnhandled keeps any handler already installed.
    OSD::SetSignal(OSD_SignalMode_SetUnhandled, Standard_False);

    try
    {
        OCC_CATCH_SIGNALS
        shape_ = readShape(filePath);
    }
    catch (const Standard_Failure& failure)
    {
        OPENLOOM_THROW_CODE(OpenLoom::GeometryException,
                            OpenLoom::GeometryException::ErrorCode::INVALID_GEOMETRY,
                            "OpenCASCADE failed reading STEP file " + filePath + ": " +
                                failure.DynamicType()->Name() + ": " + failure.GetMessageString());
    }

    spdlog::info("STEP file loaded: {}", filePath);
}

const TopoDS_Shape& StepReader3D::getShape() const
{
    return shape_;
}

namespace
{
TopoDS_Shape readShape(const std::string& filePath)
{
    STEPControl_Reader reader;
    IFSelect_ReturnStatus status = reader.ReadFile(filePath.c_str());

    if (status != IFSelect_RetDone)
    {
        OPENLOOM_THROW_CODE(OpenLoom::GeometryException,
                            OpenLoom::GeometryException::ErrorCode::INVALID_GEOMETRY,
                            "Failed to read STEP file: " + filePath);
    }

    reader.TransferRoots();
    return reader.OneShape();
}
} // namespace
