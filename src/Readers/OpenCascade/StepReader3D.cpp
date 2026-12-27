#include "StepReader3D.h"

#include "Common/Exceptions/GeometryException.h"
#include "Readers/OpenCascade/ScopedOpenCascadeSignalHandlers.h"
#include <STEPControl_Reader.hxx>
#include <Standard_ErrorHandler.hxx>
#include <Standard_Failure.hxx>
#include <spdlog/spdlog.h>

using namespace Readers;

StepReader3D::StepReader3D(const std::string& filePath)
{
    STEPControl_Reader reader;
    {
        // A malformed entity can make OpenCASCADE dereference null while it
        // reads the file; with its handlers installed that becomes a
        // Standard_Failure. They cover only the guarded calls, not the reader.
        ScopedOpenCascadeSignalHandlers signalHandlers;
        try
        {
            OCC_CATCH_SIGNALS
            if (reader.ReadFile(filePath.c_str()) != IFSelect_RetDone)
            {
                OPENLOOM_THROW_CODE(OpenLoom::GeometryException,
                                    OpenLoom::GeometryException::ErrorCode::INVALID_GEOMETRY,
                                    "Failed to read STEP file: " + filePath);
            }
            auto rootCount = reader.NbRootsForTransfer();
            auto transferredCount = reader.TransferRoots();
            if (transferredCount < rootCount)
            {
                spdlog::warn("{} of {} roots in STEP file {} gave a shape", transferredCount, rootCount, filePath);
            }
            shape_ = reader.OneShape();
        }
        catch (const Standard_Failure& failure)
        {
            OPENLOOM_THROW_CODE(OpenLoom::GeometryException,
                                OpenLoom::GeometryException::ErrorCode::INVALID_GEOMETRY,
                                "OpenCASCADE failed reading STEP file " + filePath + ": " +
                                    failure.DynamicType()->Name() + ": " + failure.GetMessageString());
        }
    }

    if (shape_.IsNull())
    {
        OPENLOOM_THROW_CODE(OpenLoom::GeometryException,
                            OpenLoom::GeometryException::ErrorCode::INVALID_GEOMETRY,
                            "STEP file " + filePath + " contains no shape that could be transferred");
    }

    spdlog::info("STEP file loaded: {}", filePath);
}

const TopoDS_Shape& StepReader3D::getShape() const
{
    return shape_;
}
