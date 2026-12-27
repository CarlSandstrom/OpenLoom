#include "ScopedOpenCascadeSignalHandlers.h"

#include <OSD.hxx>

using namespace Readers;

ScopedOpenCascadeSignalHandlers::ScopedOpenCascadeSignalHandlers()
{
    for (size_t index = 0; index < HANDLED_SIGNALS.size(); ++index)
    {
        sigaction(HANDLED_SIGNALS[index], nullptr, &previousActions_[index]);
    }
    OSD::SetSignal(OSD_SignalMode_SetUnhandled, Standard_False);
}

ScopedOpenCascadeSignalHandlers::~ScopedOpenCascadeSignalHandlers()
{
    for (size_t index = 0; index < HANDLED_SIGNALS.size(); ++index)
    {
        sigaction(HANDLED_SIGNALS[index], &previousActions_[index], nullptr);
    }
}
