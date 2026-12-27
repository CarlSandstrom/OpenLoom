#include "StepReader3D.h"

#include "Common/Exceptions/GeometryException.h"
#include "ScopedOpenCascadeSignalHandlers.h"
#include <STEPControl_Reader.hxx>
#include <Standard_ErrorHandler.hxx>
#include <Standard_Failure.hxx>
#include <spdlog/spdlog.h>

using namespace Readers;

StepReader3D::StepReader3D(const std::string& filePath)
{
    // A malformed entity can make OpenCASCADE dereference null while it reads
    // the file; with its handlers installed that becomes a Standard_Failure.
    ScopedOpenCascadeSignalHandlers signalHandlers;
    STEPControl_Reader reader;
    int rootCount = 0;
    int transferredCount = 0;

    try
    {
        OCC_CATCH_SIGNALS
        if (reader.ReadFile(filePath.c_str()) != IFSelect_RetDone)
        {
            OPENLOOM_THROW_CODE(OpenLoom::GeometryException,
                                OpenLoom::GeometryException::ErrorCode::INVALID_GEOMETRY,
                                "Failed to read STEP file: " + filePath);
        }
        rootCount = reader.NbRootsForTransfer();
        transferredCount = reader.TransferRoots();
    }
    catch (const Standard_Failure& failure)
    {
        OPENLOOM_THROW_CODE(OpenLoom::GeometryException,
                            OpenLoom::GeometryException::ErrorCode::INVALID_GEOMETRY,
                            "OpenCASCADE failed reading STEP file " + filePath + ": " +
                                failure.DynamicType()->Name() + ": " + failure.GetMessageString());
    }

    if (transferredCount == 0 || transferredCount < rootCount)
    {
        OPENLOOM_THROW_CODE(OpenLoom::GeometryException,
                            OpenLoom::GeometryException::ErrorCode::INVALID_GEOMETRY,
                            std::to_string(transferredCount) + " of " + std::to_string(rootCount) +
                                " roots in STEP file " + filePath + " could be transferred");
    }
    shape_ = reader.OneShape();

    spdlog::info("STEP file loaded: {}", filePath);
}

const TopoDS_Shape& StepReader3D::getShape() const
{
    return shape_;
}
