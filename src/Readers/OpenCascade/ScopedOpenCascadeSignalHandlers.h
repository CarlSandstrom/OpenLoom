#pragma once

#include <array>
#include <csignal>

namespace Readers
{

/**
 * @brief Installs OpenCASCADE's signal handlers for its lifetime and restores
 * the previous ones afterwards.
 *
 * With these handlers a crash inside OpenCASCADE becomes a Standard_Failure
 * that an OCC_CATCH_SIGNALS block can catch. They must not outlive the
 * OpenCASCADE call: they swallow Ctrl+C and turn any later crash into exit(1).
 */
class ScopedOpenCascadeSignalHandlers
{
public:
    ScopedOpenCascadeSignalHandlers();
    ~ScopedOpenCascadeSignalHandlers();

    ScopedOpenCascadeSignalHandlers(const ScopedOpenCascadeSignalHandlers&) = delete;
    ScopedOpenCascadeSignalHandlers& operator=(const ScopedOpenCascadeSignalHandlers&) = delete;

private:
    static constexpr std::array<int, 8> HANDLED_SIGNALS = {SIGFPE, SIGHUP, SIGINT, SIGQUIT, SIGILL, SIGBUS, SIGSYS, SIGSEGV};

    std::array<struct sigaction, HANDLED_SIGNALS.size()> previousActions_;
};

} // namespace Readers
