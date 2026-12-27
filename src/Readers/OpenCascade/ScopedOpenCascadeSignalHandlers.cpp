#include "ScopedOpenCascadeSignalHandlers.h"

#include <OSD.hxx>
#include <fenv.h>

using namespace Readers;

ScopedOpenCascadeSignalHandlers::ScopedOpenCascadeSignalHandlers() :
    previousFloatingPointTraps_(fegetexcept())
{
    for (size_t index = 0; index < HANDLED_SIGNALS.size(); ++index)
    {
        sigaction(HANDLED_SIGNALS[index], nullptr, &previousActions_[index]);
    }
    auto trapFloatingPointErrors = Standard_False;
    OSD::SetSignal(OSD_SignalMode_Set, trapFloatingPointErrors);
}

ScopedOpenCascadeSignalHandlers::~ScopedOpenCascadeSignalHandlers()
{
    for (size_t index = 0; index < HANDLED_SIGNALS.size(); ++index)
    {
        sigaction(HANDLED_SIGNALS[index], &previousActions_[index], nullptr);
    }
    fedisableexcept(FE_ALL_EXCEPT);
    feenableexcept(previousFloatingPointTraps_);
}
